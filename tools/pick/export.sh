# In the container only. Use once per checkout.
set -e
source /jazzy_ws/install/setup.bash
test ! -e mobile.urdf
test ! -e assets/generated
xacro /jazzy_ws/src/atom_mobile_description/urdf/atom_mobile.urdf.xacro > mobile.urdf
mkdir -p assets
cp -rL /jazzy_ws/src/atom_gripper_description/meshes/generated assets/
