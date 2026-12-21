set -e
source /jazzy_ws/install/setup.bash
cd /out
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p visual
cp -L /jazzy_ws/src/xarm_ros2/xarm_description/meshes/uf850/visual/*.stl visual/
cp /jazzy_ws/install/xarm_description/share/xarm_description/config/kinematics/default/uf850* .
ros2 launch atom_xarm_sim uf850_arm_only.launch.py gui:=false > simulation.log 2>&1 &
python3 /film/capture.py > capture.log 2>&1 &
sleep 16
status=0
timeout 150 ros2 run atom_xarm_sim trajectory_demo --ros-args -p hold_at_offset_sec:=1.0 > execution.log 2>&1 || status=$?
sleep 2
tail execution.log
wc -l joints.csv
exit "$status"
