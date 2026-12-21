import numpy as np
import mujoco as mj
import cv2
from scene import scene
def ik(m,d,xyz,R=None):
    J=np.zeros((6,m.nv))
    if R is None:R=np.array([[0,0,1],[0,-1,0],[1,0,0]])
    for _ in range(90):
        mj.mj_fwdPosition(m,d)
        tcp=d.site('tcp')
        A=tcp.xmat.reshape(3,3)
        err=np.r_[xyz-tcp.xpos,.5*np.cross(A.T,R.T).sum(axis=0)]
        if np.linalg.norm(err)<1e-7 and np.trace(R.T@A)>2.99:
            return d.qpos[:6].copy()
        mj.mj_jacSite(m,d,J[:3],J[3:],tcp.id)
        j=J[:,:6]
        dq=np.linalg.solve(j.T@j+1e-6*np.eye(6),j.T@err)
        d.qpos[:6]+=dq/max(1,np.linalg.norm(dq)/.3)
    raise RuntimeError((xyz,d.qpos[:6],err))

def observe(m,d,out):
    with mj.Renderer(m,480,640) as r:
        r.update_scene(d,camera='wrist')
        frame=r.render()
    cv2.imwrite(str(out/'wrist.png'),frame[:,:,::-1])
    p=cv2.aruco.DetectorParameters_create()
    p.minMarkerDistanceRate=.01
    p.minCornerDistanceRate=.01
    p.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
    corners,ids,_=cv2.aruco.detectMarkers(cv2.threshold(cv2.cvtColor(frame,cv2.COLOR_RGB2GRAY),75,255,cv2.THRESH_BINARY)[1],cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11),parameters=p)
    print('ids',ids)
    if ids is None or not {1,2}.issubset(ids.flatten()):raise ValueError('missing markers')
    f=240/np.tan(np.deg2rad(m.cam_fovy[m.camera('wrist').id]/2))
    K=np.array([[f,0,319.5],[0,f,239.5],[0,0,1]])
    # Known rack orientation at this fixed station. Joint least squares over all corners.
    points=np.array([[-y+u,v] for i in ids.flatten() for y in [scene.SLOT_Y_M[i]]
                     for u,v in [(-.02,-.02),(.02,-.02),(.02,.02),(-.02,.02)]])
    xy=np.vstack(corners).reshape(-1,2)-K[:2,2]
    s=np.sum((points-points.mean(0))*(xy-xy.mean(0)))/np.sum((points-points.mean(0))**2)
    shift=xy.mean(0)-points.mean(0)*s
    rms=np.sqrt(np.mean((xy-points*s-shift)**2))
    if not (s>0 and rms<1):raise ValueError('bad fit')
    cam=d.camera('wrist')
    center=cam.xpos+cam.xmat.reshape(3,3)@np.r_[shift[0],-shift[1],-f]/s
    print('rack tag center, px rms',center,rms)
    return center
if __name__=='__main__':
    from scene import model,Path
    out=Path('pilot')
    out.mkdir(exist_ok=True)
    m=model(out)
    d=mj.MjData(m)
    d.qpos[:6]=[1,-.4,-.6,1,1,0]
    for x in [.5305,.73]:
        print(ik(m,d,[x,-.495,.247]))
        if x<.6:observe(m,d,out)
