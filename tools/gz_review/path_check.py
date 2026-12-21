"""Cross-check absolute front direction from Gazebo joint feedback, in link_base."""
from pathlib import Path
import json
import sys
import hashlib
import numpy as np
import yaml

if len(sys.argv) not in (1,3):
    raise SystemExit("Use no arguments in Docker or RUN_DIRECTORY KINEMATICS_YAML offline")
root=Path('/out') if len(sys.argv)==1 else Path(sys.argv[1])
audit=json.loads((root/'audit.json').read_text())
complete=bool(audit.get('segments'))
params=Path('/jazzy_ws/src/xarm_ros2/xarm_description/config/kinematics/default/uf850_default_kinematics.yaml') if len(sys.argv)==1 else Path(sys.argv[2])
chain=yaml.safe_load(params.read_text())['kinematics']
raw=np.loadtxt(root/'joints.csv',delimiter=',')
assert raw.shape[1]==7 and np.isfinite(raw).all()
raw=raw[np.argsort(raw[:,0],kind='stable')]
raw=raw[np.r_[np.diff(raw[:,0])>0,True]]
start=audit['segments']['alignment']['lock_ns'] if complete else audit['pre_ns']
raw=raw[(raw[:,0]>=start)&(raw[:,0]<=audit['last_image_ns'])]
assert len(raw)>1 and abs(raw[0,0]-start)<5e7 and abs(raw[-1,0]-audit['last_image_ns'])<1e8

def R(axis,angle):
    a=np.broadcast_to(np.eye(3),np.shape(angle)+(3,3)).copy()
    i,j=(axis+1)%3,(axis+2)%3
    a[...,i,i]=a[...,j,j]=np.cos(angle)
    a[...,i,j]=-np.sin(angle)
    a[...,j,i]=np.sin(angle)
    return a

def compute(samples):
    rot=np.eye(3)
    pos=np.zeros((len(samples),3))
    for i in range(1,7):
        j=chain[f'joint{i}']
        pos+=rot@np.array([j[k] for k in ('x','y','z')])
        rot=rot@R(2,j['yaw'])@R(1,j['pitch'])@R(0,j['roll'])@R(2,samples[:,i])
    direction=rot[:,:,2]
    pitch=np.degrees(np.arctan2(direction[:,2],np.linalg.norm(direction[:,:2],axis=1)))
    return pos*1000+200*direction,pitch,pos,rot
front,pitch,position,rotation=compute(raw)
pre=json.loads((root/'pre_observation_report.json').read_text())
x,y,z,w=pre['target_pose_command']['orientation_xyzw']
command_deg=float(np.degrees(np.arcsin(np.clip(1-2*(x*x+y*y),-1,1))))
result=dict(commanded_pre_pitch_deg=command_deg,measured_start_deg=pitch[0],complete=complete,
            kinematics_sha256=hashlib.sha256(params.read_bytes()).hexdigest(),
            max_sample_interval_ms=float(np.max(np.diff(raw[:,0]))/1e6))
if complete:
    report=json.loads((root/'approach_report.json').read_text())
    second=audit['segments']['perpendicular']['lock_ns']
    windows=[('alignment',raw[:,0]<second),('perpendicular',raw[:,0]>=second)]
else:
    # This is an observation window, never an inferred command or endpoint.
    windows=[('after_pre_observation',np.ones(len(raw),dtype=bool))]
for name,mask in windows:
    f=front[mask]
    angle=pitch[mask]
    result[name]=dict(samples=len(f),pitch_min_deg=angle.min(),pitch_max_deg=angle.max(),
                      pitch_end_deg=angle[-1],front_height_range_mm=float(np.ptp(f[:,2])))
    if complete:
        endpoint=report['segments'][name]['final_geometry']['front']
        result[name]['endpoint_consistency_mm']=float(np.linalg.norm(f[-1]-np.array(endpoint)*1000))
np.savetxt(root/'horizontal.csv',np.c_[raw[:,0],front,pitch],delimiter=',',
           header='stamp_ns,front_x_mm,front_y_mm,front_z_mm,absolute_pitch_deg',comments='',
           fmt=['%.0f','%.6f','%.6f','%.6f','%.6f'])
(root/'path_check.json').write_text(json.dumps(result,indent=2,allow_nan=False))
print(result)
if (root/'pixels.json').exists():
    from optical_check import score
    score(root,pre,audit,raw[:,0],position,rotation)
