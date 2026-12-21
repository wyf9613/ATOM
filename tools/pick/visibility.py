"""Evaluate the wrist detector at candidate poses, prior to choosing standoff."""
from v2_tool import orientation,q0
from solve import ik
from scene import model
from vision import snapshot
from pathlib import Path
import mujoco as mj
import numpy as np

out=Path('visibility')
out.mkdir(exist_ok=True)
m=model(out,v2=True)
d=mj.MjData(m)
d.qpos[:6]=q0
for x in range(560,656,5):
    ik(m,d,[x/1000,-.495,.304],orientation)
    try:snapshot(m,d,out,'x'+str(x),1,[])
    except ValueError as e:print(x,e)
