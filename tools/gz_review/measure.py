"""Offline audit of native Gazebo JPEGs. No ROS or control outputs."""
from pathlib import Path
import json,math
import cv2
import numpy as np

cv2.setNumThreads(1)
out=Path('/out')
root=out/'native'
pre=json.loads((out/'pre_observation_report.json').read_text())
target=pre['target_tag_id']
assert target==1 and pre['rack_tag_ids']==[0,1,2,3]
det=cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
params=cv2.aruco.DetectorParameters_create()
# Match the original task executive instead of OpenCV defaults.
params.minMarkerDistanceRate=.01
params.minCornerDistanceRate=.02
params.minMarkerPerimeterRate=.01
params.maxMarkerPerimeterRate=4.
def measure(path):
    img=cv2.imread(str(path),cv2.IMREAD_GRAYSCALE)
    assert img.shape==(480,640)
    corners,ids,_=cv2.aruco.detectMarkers(img,det,parameters=params)
    ids=ids.flatten().tolist() if ids is not None else []
    info=dict(ids=sorted(set(ids)))
    if target in ids:
        quad=max((q[0] for q,i in zip(corners,ids) if i==target),key=cv2.contourArea)
        uv=quad.astype(float)
        # Opposite-corner intersection gives the projected centre even under perspective.
        p=np.c_[uv,np.ones(4)]
        v=np.cross(np.cross(p[0],p[2]),np.cross(p[1],p[3]))
        centre=v[:2]/v[2]
        delta=centre-[319.5,239.5]
        info.update(uv=uv.tolist(),center_px=centre.tolist(),delta_px=delta.tolist(),
                    radial_px=float(np.linalg.norm(delta)))
    return info

frames={int(path.stem):measure(path) for path in sorted((root/'wrist').glob('*.jpg'))}
(out/'pixels.json').write_text(json.dumps(frames,indent=2,allow_nan=False))
print('wrist',len(frames),'target',sum('uv' in a for a in frames.values()))
trial=json.loads((out/'trial_summary.json').read_text())
result=dict(pre_ns=round(pre['observed_tag_poses_robot'][str(target)]['stamp_sec']*1e9),
            failure=trial['failure_reason'],task_state=json.loads((out/'runtime_status.json').read_text())['state'],
            camera_frame_count=len(frames),last_image_ns=max(frames),last_image=frames[max(frames)])
if (out/'approach_report.json').exists():
    report=json.loads((out/'approach_report.json').read_text())
    assert report['camera_mode']=='rgb' and report['task']=={'tag_id':1,'action':'pick'}
    assert report['front_offset_m']==.2
    assert report['segments']['perpendicular']['tag_snapshot']==report['acceptance_tag_snapshot']
    result['segments']={}
    for name,seg in report['segments'].items():
        geo=seg['final_geometry']
        stamp=round(seg['tag_snapshot']['stamp_sec']*1e9)
        assert stamp in frames
        tcp=seg['final_tcp_pose']['position_m']
        vector=(np.array(geo['front'])-[tcp[k] for k in 'xyz'])/report['front_offset_m']
        assert abs(np.linalg.norm(vector)-1)<1e-5
        # Report absolute angle to gravity-level plane, not deviation from the pre-observation pose.
        row=dict(lock_ns=stamp,fix_image=frames[stamp],pitch_deg=math.degrees(math.asin(vector[2])),
                 sight_error_deg=math.degrees(geo['sight_angle_rad']),distance_mm=geo['distance_m']*1000,
                 lateral_mm=geo['lateral_m']*1000,planner=seg['planning_method'],
                 max_delta_tilt_deg=math.degrees(seg['max_sampled_tilt_error_rad']),
                 max_delta_height_mm=seg['max_sampled_height_error_m']*1000,
                 updates=seg['observations_during_execution'])
        result['segments'][name]=row
        print(name,row)
    start=result['segments']['alignment']['lock_ns']
    last=result['segments']['perpendicular']['lock_ns']
    assert start<last<max(frames)
    result['observed_after_lock']=sum(1 for t,r in frames.items() if t>=last and 'uv' in r)
    result['images_after_lock']=sum(t>=last for t in frames)
print('end',result['last_image'])
(out/'audit.json').write_text(json.dumps(result,indent=2,allow_nan=False))
