"""Event-based wrist feedback. No target command derived from a previous image."""
import cv2
import numpy as np
import mujoco as mj
from scene import scene

def estimated_camera(d,fault=None):
    """Ideal rigid mount plus optional fixed hand-eye errors for simulation only."""
    cam=d.camera('wrist')
    R=cam.xmat.reshape(3,3)
    p=cam.xpos.copy()
    if fault=='angle_error':
        R=R@cv2.Rodrigues(np.deg2rad([0.,1.,0.]))[0]
    elif fault=='translation_error':
        p+=R@np.array([.005,0.,0.])
    return p,R


def snapshot(m,d,out,label,target,log,fault=None,camera_offset=None):
    mj.mj_forward(m,d)
    t=float(d.time)
    with mj.Renderer(m,480,640) as r:
        r.update_scene(d,camera='wrist')
        image=r.render()
    path=out/(label+'.png')
    cv2.imwrite(str(path),image[:,:,::-1])
    xy,ref,uv,row=decode(image,label,target,t,log)
    f=240/np.tan(np.deg2rad(m.cam_fovy[m.camera('wrist').id]/2))
    camera,axes=estimated_camera(d,fault)
    pos,rms=estimate(xy,ref,target,axes,f)
    print(label,'fit',rms,'px',camera+pos,flush=True)
    if not rms<1.5:raise ValueError('bad fit: '+label)
    tag=camera+pos
    # A level approach centers the optical axis, not the TCP, on the Tag.
    # Standalone historical visibility probes used a 52 mm grip offset.
    offset=[.0995,0,.052] if camera_offset is None else [.0995,-camera_offset[1],-camera_offset[2]]
    goal=tag+np.array(offset)
    if not np.isfinite(goal).all():raise ValueError('invalid pose')
    row.update(valid=True,tag_m=tag.tolist(),goal_m=goal.tolist(),corner_px=uv.tolist(),rms_px=float(rms))
    print(label,row["ids"],goal,'rms',rms,flush=True)
    return goal,t


def decode(image,label,target,t,log):
    p=cv2.aruco.DetectorParameters_create()
    p.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
    p.minMarkerDistanceRate=.02
    p.minCornerDistanceRate=.01
    bw=cv2.threshold(cv2.cvtColor(image,cv2.COLOR_RGB2GRAY),75,255,cv2.THRESH_BINARY)[1]
    corners,ids,_=cv2.aruco.detectMarkers(bw,cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11),parameters=p)
    found=[] if ids is None else ids.flatten().tolist()
    # OpenCV can return the same contour twice after thresholding. Never
    # merge distinct locations with the same ID.
    unique={}
    for key,c in zip(found,corners):
        if key in unique and np.max(np.abs(unique[key]-c))>1.5:
            raise ValueError('ambiguous duplicate tag '+str(key))
        unique[key]=c
    found=list(unique)
    corners=list(unique.values())
    row=dict(label=label,stamp_s=t,target=target,ids=found,valid=False)
    log.append(row)
    if target not in found or len(set(found))<2 or len(set(found))!=len(found) or not set(found)<=set(scene.TAG_IDS):
        raise ValueError('no valid target: '+label)
    # Known front-facing rack attitude, unknown translation.
    ref=np.array([[scene.SLOT_Y_M[i]+u,v] for i in found
                  for u,v in [(.02,.02),(-.02,.02),(-.02,-.02),(.02,-.02)]])
    gray=cv2.cvtColor(image,cv2.COLOR_RGB2GRAY)
    # Recover the outer black quadrilateral rather than a smaller inner
    # contour. Only use black contours spatially matched to a decoded ID.
    contours,_=cv2.findContours(255-bw,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)
    quads=[]
    for contour in contours:
        if cv2.contourArea(contour,oriented=True)>=-400:continue
        poly=cv2.approxPolyDP(contour,.018*cv2.arcLength(contour,True),True)
        if len(poly)==4 and cv2.isContourConvex(poly):quads.append(poly[::-1,0,:].astype(np.float32))
    refined=[]
    for c in corners:
        choices=[np.roll(q,k,axis=0) for q in quads for k in range(4)
                 if np.max(abs(np.roll(q,k,axis=0)-c[0]))<10]
        if choices:
            c=max(choices,key=cv2.contourArea).reshape(1,4,2)
        refined.append(cv2.cornerSubPix(gray,c.copy(),(3,3),(-1,-1),
                           (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER,30,.01)))
    corners=refined
    xy=np.vstack(corners).reshape(-1,2)-[319.5,239.5]
    return xy,ref,corners[found.index(target)].reshape(4,2),row


def estimate(xy,ref,target,rotation,f):
    # Fit one translation for this selected tag using the known attitude.
    # Pixel equations avoid large ray/plane intersection errors at oblique angles.
    offsets=np.column_stack([np.zeros(len(ref)),ref[:,0]-scene.SLOT_Y_M[target],ref[:,1]])
    A=np.zeros((len(xy),2,3))
    A[:,0,0]=f
    A[:,1,1]=-f
    A[:,:,2]=xy
    A=A@rotation.T
    pos=np.linalg.lstsq(A.reshape(-1,3),-np.einsum('ijk,ik->ij',A,offsets).ravel(),rcond=None)[0]
    camera_points=(pos+offsets)@rotation
    if np.any(camera_points[:,2]>=-.03):raise ValueError('invalid depth')
    predicted=camera_points[:,:2]*[-f,f]/camera_points[:,2:]
    rms=np.sqrt(np.mean((predicted-xy)**2))
    return pos,rms
