"""Replay wrist images with fixed perturbations. These are not independent trials."""
import json
from pathlib import Path
import sys
import cv2
import numpy as np
from occupancy import classify

def verify(root):
    report=json.loads((root/'report.json').read_text())
    assert report['case'] in ('nominal','occupied')
    record=report['inspection']
    goal=np.array(report['vision'][-1]['goal_m'])
    original=cv2.cvtColor(cv2.imread(str(root/'inspection.png')),cv2.COLOR_BGR2RGB)
    camera=np.array(record['camera_m'])
    axes=np.array(record['axes'])
    is_clear=report['case']=='nominal'
    rng=np.random.default_rng(1214)
    gray=cv2.cvtColor(original,cv2.COLOR_RGB2GRAY)
    occluded=original.copy()
    cv2.fillConvexPoly(occluded,np.rint(record['patch_px']).astype('int32'),(80,80,80))
    cases=[
        ('original',original,is_clear),
        ('white',np.full_like(original,255),False),
        ('black',np.zeros_like(original),False),
        ('bore_mask',occluded,False),
        ('gray',cv2.cvtColor(gray,cv2.COLOR_GRAY2RGB),is_clear),
        ('dim',cv2.convertScaleAbs(original,alpha=.7),False),
        ('blur',cv2.GaussianBlur(original,(0,0),1),None),
        ('noise',np.clip(original+rng.normal(0,6,original.shape),0,255).astype('uint8'),None)]
    for dx in (-24,24):
        shifted=cv2.warpAffine(original,np.float32([[1,0,dx],[0,1,0]]),(640,480))
        cases.append((f'shift{dx}',shifted,False))
    rows=[]
    for name,rgb,expected in cases:
        r,_=classify(rgb,camera,axes,record['fovy_deg'],goal)
        rows.append(dict(case=name,expect_clear=expected,**r))
    (root/'inspection_tests.json').write_text(json.dumps(rows,indent=2))
    print(root,[(r['case'],r['status']) for r in rows],flush=True)
    assert rows[0]['status']==record['status']
    for r in rows:
        clear=r['status']=='clear'
        if r['expect_clear'] is not None:
            assert clear==r['expect_clear'],(root,r['case'])
        if not is_clear:
            assert not clear,(root,r['case'])

if __name__=='__main__':
    if not __debug__:raise RuntimeError('Run without Python optimization')
    for path in sys.argv[1:]:
        verify(Path(path))
