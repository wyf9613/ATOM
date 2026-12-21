"""Wrist-image consistency gate for the last approach. No access to tube or rack bodies."""
import cv2
import numpy as np
import mujoco as mj

def locate(frame,campos,axes,fovy,goal):
    # The upper guide has a 28 mm outside dimension and a 20 mm opening.
    # goal is the pose estimated from Tag 2, not the commanded rack motion.
    f=240/np.tan(np.deg2rad(fovy/2))
    samples=[]
    for a in (.014,.010):
        for side in (-a,a):
            q=np.linspace(-.80*a,.80*a,24)
            samples.extend([np.c_[q,np.full_like(q,side)],np.c_[np.full_like(q,side),q]])
    samples=np.array(samples)
    points=goal+np.dstack((samples,np.full((8,24),-.029)))
    local=(points-campos)@axes
    if np.any(local[:,:,2]>=0):raise ValueError('guide behind camera')
    uv=local[:,:,:2]*[-f,f]/local[:,:,2:]+[319.5,239.5]
    # Search for a translation of the ring outline near the expected pixel.
    gray=cv2.cvtColor(frame,cv2.COLOR_RGB2GRAY)
    edges=cv2.Canny(cv2.GaussianBlur(gray,(3,3),0),16,40)
    distance=cv2.distanceTransform(255-edges,cv2.DIST_L2,3)
    if np.any(uv.min(axis=(0,1))<[60,45]) or np.any(uv.max(axis=(0,1))>[579,434]):
        raise ValueError('guide outside image')
    pts=np.rint(uv).astype(int)
    dx,dy=np.meshgrid(np.arange(-55,56),np.arange(-40,41))
    x=pts[:,:,0]+dx.reshape(-1,1,1)
    y=pts[:,:,1]+dy.reshape(-1,1,1)
    cost=np.minimum(distance[y,x],5).mean(axis=2)
    scores=cost.mean(axis=1)
    idx=np.argmin(scores)
    offset=np.array([dx.ravel()[idx],dy.ravel()[idx]])
    contrast=np.min(scores[np.hypot(dx.ravel()-offset[0],dy.ravel()-offset[1])>8])-scores[idx]
    good=int(np.count_nonzero(cost[idx]<2.1))
    visible=bool(scores[idx]<1.75 and good>=6 and contrast>.35)
    return dict(offset_px=offset.tolist(),score=float(scores[idx]),sides=good,
                contrast=float(contrast),visible=visible,
                aligned=bool(visible and np.linalg.norm(offset)<=5)),uv

def gate(m,d,goal,out,fault=None):
    mj.mj_forward(m,d)
    with mj.Renderer(m,480,640) as r:
        r.update_scene(d,camera='wrist')
        frame=r.render()
    from vision import estimated_camera
    camera,axes=estimated_camera(d,fault)
    row,uv=locate(frame,camera,axes,m.cam_fovy[m.camera('wrist').id],goal)
    row['stamp_s']=float(d.time)
    cv2.imwrite(str(out/'guide.png'),frame[:,:,::-1])
    mark=frame.copy()
    for line in uv:
        cv2.polylines(mark,[np.rint(line).astype('int32')],False,(255,175,40),2)
        if row['visible']:
            cv2.polylines(mark,[np.rint(line+row['offset_px']).astype('int32')],False,(40,245,150),2)
    cv2.imwrite(str(out/'guide_check.png'),mark[:,:,::-1])
    print('guide',row)
    return row

if __name__=='__main__':
    from pathlib import Path
    import sys,json
    for folder in sys.argv[1:]:
        root=Path(folder)
        m=mj.MjModel.from_xml_path(str(root/'scene.xml'))
        d=mj.MjData(m)
        report=json.loads((root/'report.json').read_text())
        i=round(dict(report['events'])['Lower']/.04)
        d.qpos[:]=np.load(root/'frames.npy')[i]
        d.mocap_pos[0]=np.load(root/'rack.npy')[i]
        d.time=.04*i
        goal=np.array(report['vision'][-1]['goal_m'])
        print(root,gate(m,d,goal,root))
