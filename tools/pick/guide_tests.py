"""Frozen-view image perturbations. These are not new robot trials."""
import csv,json,sys
from pathlib import Path
import cv2
import numpy as np
import mujoco as mj
from aperture import locate

root=Path(sys.argv[1])
m=mj.MjModel.from_xml_path(str(root/'scene.xml'))
d=mj.MjData(m)
report=json.loads((root/'report.json').read_text())
i=int(report['guide']['stamp_s']/.04)
d.qpos[:]=np.load(root/'frames.npy')[i]
mj.mj_forward(m,d)
cam=d.camera('wrist')
goal=np.array(report['vision'][-1]['goal_m'])
rgb=cv2.imread(str(root/'guide.png'))[:,:,::-1]
rng=np.random.default_rng(1213)
tests=[]
for dx in [-45,-34,-10,-6,-3,0,3,6,10,34,45,80]:
    tests.append((f'x{dx}',cv2.warpAffine(rgb,np.float32([[1,0,dx],[0,1,0]]),(640,480)),abs(dx)<5))
tests.extend([('black',np.zeros_like(rgb),False),('white',np.full_like(rgb,255),False),
              ('noise_only',rng.integers(0,256,rgb.shape,dtype='uint8'),False)])
for sigma in [1,4,12]:
    tests.append((f'blur{sigma}',cv2.GaussianBlur(rgb,(0,0),sigma),None))
for std in [2,5,10,20]:
    tests.append((f'noise{std}',np.clip(rgb+rng.normal(0,std,rgb.shape),0,255).astype('uint8'),None))
records=[]
for key,img,expected in tests:
    r,_=locate(img,cam.xpos,cam.xmat.reshape(3,3),m.cam_fovy[m.camera('wrist').id],goal)
    records.append(dict(case=key,expected=expected,**r))
    print(key,r['offset_px'],r['aligned'],expected)
(root/'guide_tests.json').write_text(json.dumps(records,indent=2))
assert all(r['expected'] is None or r['aligned']==r['expected'] for r in records)
