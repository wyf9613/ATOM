"""ATOM wireless button pen W1, millimetres. Build with CadQuery 2.6.1."""
from pathlib import Path
import itertools
import json
import sys
import zipfile
import cadquery as cq

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from source_cad.button_simple.build import axial, cross, box, rod, housing, switch_case, HEIGHT, AXES

OUT = ROOT / 'output/Button_wireless'
BLUE, DARK, GOLD = (.10,.36,.49), (.09,.17,.24), (.99,.58,.08)
GREEN, STEEL, RED = (.03,.62,.49), (.65,.73,.80), (.89,.26,.15)
POSTS = (-11,11)
XPOST = 115


def zpin(x,y,z0,z1,r):
    return cq.Solid.makeCylinder(r,z1-z0,(x,y,z0))


def plate(x0,x1,w,z0,z1,r):
    return cq.Workplane(obj=box(x0,x1,w,z0,z1)).edges('|Z').fillet(r).val()


def profile(points,w):
    return cq.Workplane('XZ').polyline(points).close().extrude(w/2,both=True).val()


def front():
    part = housing().cut(cross(19.3,17.6,1.2,24))
    return part.cut(box(40,46,12,11,13)).clean()


def cartridge():
    # M3 cross bolt retains both the spring pilot and battery tray.
    stem = axial(40,54,2.5).fuse(axial(54,85,7.8)).cut(cross(77,0,1.8,20))
    shell = plate(84.6,134,29,-11,9,4)
    shell = shell.cut(plate(86.6,132,25,-9,12,2))
    for y in POSTS:
        shell = shell.fuse(zpin(XPOST,y,-10,9,3.15))
        shell = shell.cut(zpin(XPOST,y,-12,10,1.25))
    return shell.fuse(stem).cut(box(84,88,8,6,10)).clean()


def cover():
    # Raised bridge leaves the two side gripping flats unobstructed.
    hood = profile([(14.5,11.3),(14.5,22),(17.5,25),(38.5,25),(40,23.5),(40,11.3)],18.5)
    hood = hood.cut(box(16.6,38.5,14,10,22.5)).cut(cross(19.3,17.6,1.2,24))
    # Access windows around the adjustable M2 switch fasteners.
    hood = hood.cut(box(21.6,33.6,22,10,20.4))
    bridge = profile([(37,11.3),(96,11.3),(96,12),(92,16.5),(45,16.5),(37,24.5)],11)
    lid = plate(84.6,134,29,9,11.3,4)
    hood = hood.fuse(bridge,lid).cut(box(16.6,38.5,14,10,22.5))
    hood = hood.cut(box(36,93,7,11.2,14.6)).cut(box(84.6,93,7,7,14.6))
    for y in POSTS:
        hood = hood.cut(zpin(XPOST,y,8,14,1.25))
    return hood.clean()


def print_parts():
    return dict(body=front(),tail=cartridge(),cover=cover(),rod8=rod(8),rod5=rod(5),
                shim=axial(52,54,7.3).cut(axial(51,55,2.9)))


def refs():
    # Bounding geometry, no manufacturing details for electronics.
    parts = {'switch':(switch_case(),DARK), 'tail_pin':(cross(77,0,1.5,30),STEEL),
             'hood_pin':(cross(19.3,17.6,1,24),STEEL),
             'CR2032_pack':(zpin(98,0,-8.5,-3,11),GOLD),
             'PH2_pair':(box(89,107,9,-1.5,5.5),STEEL),
             'JDY23':(box(111,130.6,14.94,-8.5,-6.7),GREEN)}
    for i,y in enumerate(POSTS):
        parts['post'+str(i)]=(zpin(XPOST,y,-14,14,1),STEEL)
    for i,x in enumerate(AXES):
        parts['switch_pin'+str(i)]=(cross(x,HEIGHT,1,20),STEEL)
    for i,x in enumerate((22.4,27.5,32.6)):
        parts['terminal'+str(i)]=(box(x-.5,x+.5,.4,HEIGHT+1.5,HEIGHT+5.1),STEEL)
    return parts


def display(p,d):
    items = {'body':(p['body'],BLUE),'tail':(p['tail'],DARK),'cover':(p['cover'],GREEN),
             'rod':(p['rod'+str(d)],GOLD),**refs()}
    wire = cq.Wire.makeHelix(27.4/10,27.4,3.7)
    coil = cq.Workplane('XZ').center(3.7,0).circle(.3).sweep(wire).val()
    items['spring']=(coil.rotate((0,0,0),(0,1,0),90).translate((26.3,0,0)),STEEL)
    items['lever_OP']=(profile([(23,HEIGHT-6.8),(33.6,HEIGHT-5.3),
                             (33.6,HEIGHT-5),(23,HEIGHT-6.5)],3),RED)
    return items


def inspect(p):
    count = 0
    def clear(a,b,tag):
        nonlocal count
        volume = a.intersect(b).Volume()
        assert volume < 1e-5, (tag,volume)
        count += 1
    fixed = {k:p[k] for k in ('body','tail','cover','shim')}
    fixed.update({k:s for k,(s,c) in refs().items()})
    for (a,s),(b,t) in itertools.combinations(fixed.items(),2):
        clear(s,t,(a,b))
    for h in (13.6,17):
        for x in AXES:
            for key in ('body','cover'):
                clear(cross(x,h,1,20),p[key],('slot',h,x,key))
                clear(fixed['switch'].translate((0,0,h-HEIGHT)),p[key],('case',h,key))
                # 4.5 mm OD head/washer outside each switch cheek
                for y in (-8.5,8.5):
                    clear(cross(x,h,2.25,4).translate((0,y,0)),p[key],('washer',key,x,h))
    for d in (8,5):
        for dx in range(9):
            s = p['rod'+str(d)].translate((dx,0,0))
            for k,t in fixed.items():
                clear(s,t,(d,dx,k))
            for shim in (0,2):
                spring = axial(26+dx,54-shim,4).cut(axial(25+dx,55,2.8))
                for t in (s,p['body'],p['tail'],fixed['switch']):
                    clear(spring,t,('spring',d,dx,shim))
        assert p['rod'+str(d)].translate((8.1,0,0)).intersect(p['tail']).Volume()>1
    # Service checks, fasteners removed. The cap lifts vertically.
    for dz in (1,4,9,15,24):
        for key in ('body','tail','switch','switch_pin0','switch_pin1'):
            clear(p['cover'].translate((0,0,dz)),fixed[key],('cover lift',dz,key))
    for key in ('cover','body','tail'):
        clear(box(38,91,5,12,14),fixed[key],('wire',key))
    return count


def main():
    folder=OUT/'print'
    folder.mkdir(exist_ok=True,parents=True)
    p=print_parts()
    sizes={}
    names=[]
    for key,s in p.items():
        n=1 if key.startswith('rod') else 2
        path=folder/f'{key}_x{n}.step'
        names.append(path)
        cq.exporters.export(s,str(path))
        t=cq.importers.importStep(str(path)).val()
        assert t.isValid() and len(t.Solids())==1 and abs(t.Volume()-s.Volume())<.001,key
        p[key]=t
        b=t.BoundingBox()
        sizes[key]=[round(x,3) for x in (b.xlen,b.ylen,b.zlen)]
        print(key,sizes[key],flush=True)
    checks=inspect(p)
    for d in (8,5):
        items=display(p,d)
        assy=cq.Assembly(name='ATOM_W1')
        for name,(s,c) in items.items():
            assy.add(s,name=name,color=cq.Color(*c))
        path=OUT/f'W1_D{d}_reference.step'
        assy.export(str(path))
        assert len(cq.importers.importStep(str(path)).val().Solids())==len(items)
    with zipfile.ZipFile(OUT/'W1_print_2pens.zip','w',zipfile.ZIP_DEFLATED) as z:
        for f in names:
            z.write(f,f.name)
        z.writestr('README.txt','ATOM W1 试配，两套共10件。mm，1:1。x2各两件，x1各一件。两片shim为选装。请报价前确认内腔清粉、长槽及通孔清理、滑动配合，禁止自行缩放、攻丝或粘合。')
    with zipfile.ZipFile(OUT/'W1_print_2pens.zip') as z:
        assert z.testzip() is None and len(z.namelist())==7
    report=dict(cadquery=cq.__version__,bbox_mm=sizes,clearance_checks=checks,
                assembly_solids=len(items),rod_travel_samples_mm=list(range(9)),
                max_overlap_mm3=1e-5,physical_samples=0)
    (OUT/'checks.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report)

if __name__=='__main__':
    main()
