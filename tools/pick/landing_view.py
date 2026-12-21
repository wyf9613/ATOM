import sys
from pathlib import Path
import cv2
import mujoco as mj
import numpy as np
import json
for folder in sys.argv[1:]:
    root=Path(folder)
    m=mj.MjModel.from_xml_path(str(root/'scene.xml'))
    d=mj.MjData(m)
    t=dict(json.loads((root/'report.json').read_text())['events'])['Lower']
    i=round(t/.04)
    d.qpos[:]=np.load(root/'frames.npy')[i]
    d.mocap_pos[0]=np.load(root/'rack.npy')[i]
    mj.mj_forward(m,d)
    with mj.Renderer(m,480,640) as r:
        r.update_scene(d,camera='wrist')
        cv2.imwrite(str(root/'down.png'),r.render()[:,:,::-1])
