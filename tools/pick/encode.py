"""Mac: encode and check all images from a single run."""
import sys,json
from pathlib import Path
import imageio_ffmpeg as ff
from PIL import Image
import numpy as np

root,dst=map(Path,sys.argv[1:])
if dst.exists():raise FileExistsError(dst)
paths=sorted(root.glob('frame????.jpg'))
assert len(paths)==len(np.load(root/'frames.npy'))
writer=ff.write_frames(str(dst),(1280,720),fps=25,codec='libx264',output_params=['-movflags','+faststart','-threads','3'])
writer.send(None)
try:
    for i,path in enumerate(paths):
        assert path.name==f'frame{i:04}.jpg'
        with Image.open(path) as img:
            assert img.size==(1280,720)
            writer.send(img.convert('RGB').tobytes())
finally:writer.close()
reader=ff.read_frames(str(dst))
meta=next(reader)
assert meta['codec']=='h264' and meta['size']==(1280,720) and meta['fps']==25
thumbs=[]
for i,data in enumerate(reader):
    if i%25==0:
        frame=np.frombuffer(data,np.uint8).reshape(720,1280,3)
        thumbs.append([crop.astype(float) for crop in (frame[130:644:6,20:803:6],frame[55:367:6,840:1255:6],frame[412:710:6,845:1255:6])])
assert i+1==len(paths)
for v in zip(*thumbs):
    assert np.mean(np.std(v,axis=0))>1
print(json.dumps(dict(meta,frames=i+1),indent=2))
