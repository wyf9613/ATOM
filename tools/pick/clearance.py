"""Screen a fixed-height approach of V2 tooling in mm. Not an IK check."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import csv
import json

root=Path('/work') if Path('/work/mobile.urdf').exists() else Path('tmp/pick')
urdf=ET.parse(root/'mobile.urdf')
work=root/'retreat4/shift'
out=root/'envelope'
out.mkdir(exist_ok=True)
def xyz(s):
    return np.array(list(map(float,s.split())))*1000
def link(name):
    return urdf.find(f'.//link[@name="{name}"]')
def joint(name):
    return urdf.find(f'.//joint[@name="{name}_joint"]')
def offset(name):
    j=joint(name)
    if j is None or j.find('origin') is None:return np.zeros(3)
    return xyz(j.find('origin').get('xyz','0 0 0'))
zmount=offset('gripper_mount')[2]
# Grip station for analysis: 10 mm inside the physical finger ends. Tool coordinates
# in gripper_base, distinct from the outboard reporting TCP.
grip=np.array([-1.84027,.475,158.036])
tools={}
for name in ['gripper_base','flange_adapter','camera_bracket','esp32_bracket',
             'd435i_body','left_finger','right_finger']:
    c=link(name).find('collision')
    pos=xyz(c.find('origin').get('xyz'))+offset(name)
    if name=='flange_adapter':pos[2]-=zmount
    tools[name]=(pos-grip,xyz(c.find('geometry/box').get('size'))/2)
boxes={}
for sdf,origin in [('rack',[700,-460,138]),('shelf',[700,-460,0])]:
    for g in ET.parse(work/(sdf+'.sdf')).findall('.//collision'):
        boxes[g.get('name').removesuffix('_collision')]=(xyz(g.findtext('pose'))[:3]+origin,
                                                       xyz(g.findtext('geometry/box/size'))/2)
grasp=np.array([730.,-495.,219.])
def rotation(pitch,clock):
    c,s=np.cos(np.deg2rad(pitch)),np.sin(np.deg2rad(pitch))
    return np.array([[0,s*clock,c],[clock,0,0],[0,c*clock,-s]])
def sweep(R):
    # Both sets of boxes share a lateral axis. The 5 remaining candidate normals
    # are sufficient for the 2-D oriented rectangle plus its horizontal sweep.
    axes=np.vstack([np.eye(3),R[:,1:].T])
    for part,(local,half) in tools.items():
        start=grasp+R@local
        extent=np.abs(axes@R)@half
        for obj,(center,size) in boxes.items():
            # Parameter u is distance before the grasp, 0 to 210 mm.
            v=axes[:,0]
            a=axes@(start-center)
            b=extent+np.abs(axes)@size
            fixed=abs(v)<1e-9
            if np.any(abs(a[fixed])>=b[fixed]):continue
            t1=(a[~fixed]-b[~fixed])/v[~fixed]
            t2=(a[~fixed]+b[~fixed])/v[~fixed]
            lo,hi=max(0,np.minimum(t1,t2).max()),min(210,np.maximum(t1,t2).min())
            if hi>lo:yield part,obj,lo,hi
def witness():
    # Direct STL vertex inside a solid rail is positive evidence; absence
    # of vertices is not proof of clearance. Sample the straight sweep.
    obj,half=boxes['front_rail']
    for name in ['gripper_base','camera_bracket','esp32_bracket']:
        mesh=link(name).find('visual/geometry/mesh').get('filename').split('meshes/')[1]
        data=np.fromfile(root/'assets'/mesh,dtype='(12,)f4,u2',offset=84)
        v=data['f0'][:,3:].reshape(-1,3)
        xyzg=np.stack([v[:,1]-43.494,-v[:,2]-22.225,-v[:,0]+28.836],1)
        for clock in [1,-1]:
            xyz0=(xyzg-grip)@rotation(0,clock).T+grasp
            mask=(np.abs(xyz0[:,1:]-obj[1:])<half[1:]-.05).all(axis=1)
            x=xyz0[mask]
            margin=x[:,0]-obj[0]
            ok=np.where((margin>0)&(margin<210))[0]
            if len(ok):
                idx=ok[0]
                yield dict(part=name,clock=clock,remaining_mm=margin[idx],
                           vertex_world_mm=[obj[0],*x[idx,1:]],rail_center_mm=obj.tolist(),rail_half_mm=half.tolist())

if __name__=='__main__':
    with (out/'sweep.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['camera','pitch_deg','part','obstacle','remaining_min_mm','remaining_max_mm'])
        for clock in [1,-1]:
            for pitch in range(0,91,5):
                hits=list(sweep(rotation(pitch,clock)))
                for row in hits:w.writerow(['below' if clock==1 else 'above',pitch,*row])
                print(clock,pitch,sorted(set(h[0] for h in hits)))
    evidence=list(witness())
    (out/'vertices.json').write_text(json.dumps(evidence,indent=2))
    print(evidence)
