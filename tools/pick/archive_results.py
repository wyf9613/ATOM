"""Package selected evidence without generated CAD meshes or temporary dependencies."""
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
import hashlib,json
from check import verify

root=Path('tmp/pick')
runs=['final_guide/'+s for s in ('nominal','shift','late_shift','blind_shift','high_support')]
runs+=['reverse/nominal','reverse/shift']
runs+=['parked_guards/'+s for s in ('occluded','late_hidden','place_stale','drift','empty')]
runs+=['slick_retest/slick','guarded_cal/angle_error','guarded_cal/translation_error']
dst=Path('output/ATOM_reobservation_20261213.zip')
summary={}
files=[]
for run in runs:
    directory=root/run
    report=verify(directory)
    summary[run]=report['result']
    for f in directory.iterdir():
        if f.suffix in ('.csv','.json','.npy','.png'):
            files.append((f,str(f.relative_to(root))))
for f in [Path('docs/REOBSERVATION.md'),Path('docs/TUBE_PICK_PLAN.md'),*Path('tools/pick').glob('*.py'),*Path('tools/pick').glob('*.sh'),Path('tools/pick/README.md'),*Path('output/video').glob('ATOM_V2_*.mp4')]:
    files.append((f,str(f)))
manifest={}
with ZipFile(dst,'x',compression=ZIP_DEFLATED) as z:
    for f,name in files:
        data=f.read_bytes()
        manifest[name]=hashlib.sha256(data).hexdigest()
        z.writestr(name,data)
    z.writestr('summary.json',json.dumps(summary,indent=2))
    z.writestr('sha256.json',json.dumps(manifest,indent=2))
with ZipFile(dst) as z:
    assert z.testzip() is None
    assert len(z.namelist())==len(set(z.namelist()))
    for k,h in manifest.items():assert hashlib.sha256(z.read(k)).hexdigest()==h
print(len(files),dst.stat().st_size)
