"""Offline sensitivity of target estimation. Fixed logged images, no motion commands."""
import csv,json,sys
from pathlib import Path
import cv2
import numpy as np
import mujoco as mj
from vision import decode,estimate

def analyse(root):
    m=mj.MjModel.from_xml_path(str(root/'scene.xml'))
    d=mj.MjData(m)
    out=[]
    frames=np.load(root/'frames.npy')
    report=json.loads((root/'report.json').read_text())
    for item in report['vision']:
        idx=int(item['stamp_s']/.04)
        d.qpos[:]=frames[idx]
        mj.mj_forward(m,d)
        label=item['label']
        frame=cv2.imread(str(root/(label+'.png')))[:,:,::-1].copy()
        tid=item['target']
        xy,ref,_,_=decode(frame,label,tid,item['stamp_s'],[])
        cam=d.camera('wrist')
        f=240/np.tan(np.deg2rad(m.cam_fovy[m.camera('wrist').id]/2))
        R=cam.xmat.reshape(3,3)
        pos,rms=estimate(xy,ref,tid,R,f)
        assert np.linalg.norm(cam.xpos+pos-item['tag_m'])<1e-5
        print(root,label,'verified detector pose')
        for axis in range(3):
            for angle in [-2,-1,-.5,-.25,0,.25,.5,1,2]:
                shift=cv2.Rodrigues(np.eye(3)[axis]*np.deg2rad(angle))[0]
                new,err=estimate(xy,ref,tid,R@shift,f)
                delta=(new-pos)*1e3
                out.append(dict(view=label,axis='xyz'[axis],angle_deg=angle,
                                fit_rms_px=err,accepted=err<1.5,
                                delta_x_mm=delta[0],delta_y_mm=delta[1],
                                delta_z_mm=delta[2],xy_mm=np.linalg.norm(delta[:2])))
    with (root/'camera_errors.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(out[0]))
        w.writeheader()
        w.writerows(out)
    for deg in [.25,.5,1,2]:
        subset=[o for o in out if o['view']=='confirm' and abs(o['angle_deg'])==deg]
        print(deg,'deg max xy delta',max(o['xy_mm'] for o in subset),
              'accepted',sum(o['accepted'] for o in subset),'of',len(subset))
for folder in sys.argv[1:]:
    analyse(Path(folder))
