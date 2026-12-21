import rclpy,csv
from sensor_msgs.msg import JointState
rclpy.init()
node=rclpy.create_node('film_recorder')
with open('/out/joints.csv','w',buffering=1) as f:
    writer=csv.writer(f)
    def save(m):
        pos=dict(zip(m.name,m.position))
        t=m.header.stamp
        if 'joint6' in pos:
            writer.writerow([t.sec+t.nanosec/1e9]+[pos['joint'+str(i)] for i in range(1,7)])
    node.create_subscription(JointState,'/joint_states',save,50)
    rclpy.spin(node)
