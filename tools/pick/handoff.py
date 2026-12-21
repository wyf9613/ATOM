"""Read-only offline boundary from successful Gazebo report to a new contact scene."""
import json
import math
from pathlib import Path
import numpy as np

def front_position(directory):
    directory=Path(directory)
    status=json.loads((directory/'runtime_status.json').read_text())
    data=json.loads((directory/'approach_report.json').read_text())
    if (status['state']!='SUCCEEDED' or data['stage']!='approach' or
        data['task']['tag_id']!=1 or data['task']['action']!='pick' or
        data['front_offset_m']!=.20 or data['final_distance_m']!=.10):
        raise ValueError('expected completed 100 mm approach to slot 1')
    seg=data['segments']['perpendicular']
    if seg['final_tcp_pose']['frame_id']!='link_base':
        raise ValueError('unexpected coordinate frame')
    x,y,z=seg['final_geometry']['front']
    c,s=math.cos(-1.571),math.sin(-1.571)
    pos=np.array([x*c-y*s,x*s+y*c,z])
    if not np.isfinite(pos).all() or np.linalg.norm(pos-[.5305,-.495,.247])>.03:
        raise ValueError('outside fixed station initialization envelope')
    return pos
