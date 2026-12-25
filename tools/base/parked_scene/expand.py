"""Use the same default assembly as the parked MoveGroup check, no running node."""
from pathlib import Path
from check_mobile_moveit import parameters

params = parameters(0.169)
if params['allow_trajectory_execution'] is not False:
    raise RuntimeError('Expected planning-only configuration')
for key, filename in [('robot_description','mobile.urdf'),
                      ('robot_description_semantic','mobile.srdf')]:
    Path('/results',filename).write_text(params[key])
