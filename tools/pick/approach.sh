set -e
source /jazzy_ws/install/setup.bash
mkdir "$1"
cd "$1"
python3 /code/refresh.py
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
launch=$(ros2 pkg prefix --share atom_xarm_sim)/launch/uf850_arm_only.launch.py
sed -i 's/-s -r -v 3/-s -r --headless-rendering -v 3/' "$launch"
ros2 launch atom_xarm_sim uf850_arm_only.launch.py camera_mode:=rgb demo_gripper:=true gui:=false > launch.log 2>&1 &
ros2 run atom_xarm_sim pre_observation_target_pose --ros-args -p target_distance_m:=0.35 > target.log 2>&1 &
sleep 18
timeout 300 ros2 run atom_xarm_sim task_executive --ros-args -p camera_mode:=rgb -p depth_registered:=true -p output_dir:="$PWD" > executive.log 2>&1
