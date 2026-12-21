"""Contact candidate from the expanded 7877811 mobile stack. SI units."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from clearance import link,rotation,tools,grip
from v2_scan import clock,contact,limits
from scene import vec
import os

angle=0.0  # Level tool, front-facing wrist camera.
orientation=rotation(angle,1)@clock.T
q0=np.array([.45,-.85,-1.12,-1.13,1.46,.24])
gap0=.03968054
cad=np.array([[0,1,0],[0,0,-1],[-1,0,0]])
def quat(R):
    q=np.zeros(4)
    mj.mju_mat2Quat(q,np.ascontiguousarray(R).flatten())
    return vec(q)

def install(xml,mu):
    doc=ET.fromstring(xml)
    arm=doc.find(".//body[@name='link6']")
    asset=doc.find('asset')
    for item in list(arm):
        if item.tag not in ('joint','geom') or (item.tag=='geom' and item.get('type')!='mesh'):
            arm.remove(item)
    act=doc.find('actuator')
    act.clear()
    ET.SubElement(arm,'site',name='tcp',pos=vec(contact),size='.0001',rgba='0 0 0 0')
    # Nominal imager located on the front face of the D435i review envelope.
    ET.SubElement(arm,'camera',name='wrist',pos='-.073 0 .16205',xyaxes='0 1 0 1 0 0',fovy='46.826')
    for name,(relative,half) in tools.items():
        parent=arm
        if name.endswith('_finger'):
            side=name.split('_')[0]
            s=1 if side=='left' else -1
            parent=ET.SubElement(arm,'body',name=side)
            ET.SubElement(parent,'joint',type='slide',name=side,axis=vec(clock@[-s,0,0]),range='-.005 .015',damping='7')
            ET.SubElement(act,'position',joint=side,kp='600',forcerange='-4 4')
            # Flat contact strips inside the distal CAD contour. Raised guide
            # blocks are separate external collision proxies, not contact pads.
            def box(label,pos,size,mass):
                ET.SubElement(parent,'geom',type='box',name=side+label,
                  pos=vec(clock@((np.array(pos)+[0,0,51.964])*.001)),size=vec(np.array(size)*.0005),
                  quat=quat(clock),mass=mass,friction=f"{mu} .0001 .00001",rgba='0 0 0 0')
            box('_pad',[-1.84027+s*22.84027,.475,140.036],[6,20,56],'.025')
            box('_finger',[-1.84027+s*31.84,.475,91.036],[24,62,42],'.025')
        else:
            ET.SubElement(arm,'geom',name=name,type='box',pos=vec(contact+clock@relative*.001),
                size=vec(half*.001),quat=quat(clock),rgba='0 0 0 0' if name!='d435i_body' else '.53 .57 .61 1')
        visual=link(name).find('visual')
        mesh=visual.find('geometry/mesh')
        if mesh is None:continue
        path=Path('/work/assets')/mesh.get('filename').split('meshes/')[1]
        ET.SubElement(asset,'mesh',name=name,file=str(path),scale='.001 .001 .001')
        color=visual.find('material/color').get('rgba')
        ET.SubElement(parent,'geom',name=name+'_visual',type='mesh',mesh=name,
            quat=quat(clock@cad),pos=vec(clock@[-.043494,-.022225,.0808]),
            rgba=color,contype='0',conaffinity='0',mass='0')
    if os.environ.get("PARKED")=="1":
        from parked import mount
        mount(doc)
    return ET.tostring(doc,encoding='unicode')

if __name__=='__main__':
    from scene import model
    import cv2
    from solve import ik
    root=Path('screen'+str(angle))
    root.mkdir(exist_ok=True)
    m=model(root,v2=True)
    d=mj.MjData(m)
    d.qpos[:6]=q0
    with mj.Renderer(m,480,640) as r:
        for i,p in enumerate([[.52,-.495,.304],[.60,-.495,.304],[.63,-.495,.304],
                              [.66,-.495,.304],[.73,-.495,.304],[.73,-.495,.219]]):
            q=ik(m,d,p,orientation)
            mj.mj_forward(m,d)
            print(i,p,q,'contacts',[(m.geom(c.geom[0]).name,m.geom(c.geom[1]).name) for c in d.contact][:4])
            for cam in ['wrist','close','global']:
                r.update_scene(d,camera=cam)
                cv2.imwrite(str(root/f'{cam}{i}.png'),r.render()[:,:,::-1])
