"""Record Gazebo joint feedback at native simulation timestamps, no control."""
from pathlib import Path
import csv
import rclpy
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data as qos

rclpy.init()
node=rclpy.create_node('atom_review_recorder')
out=Path('/out')
joints=csv.writer((out/'joints.csv').open('x',buffering=1))
def stamp(msg):
    t=msg.header.stamp
    return t.sec*1000000000+t.nanosec
def save_pose(msg):
    q=dict(zip(msg.name,msg.position))
    if all('joint'+str(i) in q for i in range(1,7)):
        joints.writerow([stamp(msg)]+[q['joint'+str(i)] for i in range(1,7)])
node.create_subscription(JointState,'/joint_states',save_pose,qos)
print('Recorder ready',flush=True)
try:rclpy.spin(node)
except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
