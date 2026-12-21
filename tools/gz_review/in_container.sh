#!/bin/bash
set -e
source /jazzy_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LIBGL_ALWAYS_SOFTWARE=1
export OPENBLAS_NUM_THREADS=1
launch=$(ros2 pkg prefix --share atom_xarm_sim)/launch/uf850_arm_only.launch.py
python3 /review/setup_views.py "$launch"
# Reuse the original stopped-frame refresh overlay without changing its gate.
python3 /refresh.py
python3 -u /review/record.py > recorder.log 2>&1 &
recorder=$!
python3 -u /review/native.py > native.log 2>&1 &
native=$!
ros2 launch atom_xarm_sim uf850_arm_only.launch.py camera_mode:=rgb demo_gripper:=true gui:=false > launch.log 2>&1 &
launch_pid=$!
ros2 run atom_xarm_sim pre_observation_target_pose --ros-args -p target_distance_m:=0.35 > target.log 2>&1 &
for i in {1..75}; do
  sleep 1
  kill -0 "$recorder" "$launch_pid" "$native"
  if test -s joints.csv && compgen -G 'native/global/*.jpg' >/dev/null &&
     compgen -G 'native/detail/*.jpg' >/dev/null && compgen -G 'native/wrist/*.jpg' >/dev/null; then break; fi
done
for name in global detail wrist; do
  compgen -G "native/$name/*.jpg" >/dev/null || { echo "Missing native $name"; exit 2; }
done
test -s joints.csv
sleep 3
echo "Gazebo cameras ready"
status=0
timeout 540 ros2 run atom_xarm_sim task_executive --ros-args -p camera_mode:=rgb -p depth_registered:=true -p output_dir:=/out > executive.log 2>&1 || status=$?
sleep 3
tail -5 executive.log
echo "$status" > executive.exit
exit "$status"
