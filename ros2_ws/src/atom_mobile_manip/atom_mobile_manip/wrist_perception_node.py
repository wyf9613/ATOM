#!/usr/bin/env python3
"""Standard ROS 2 wrist AprilTag 36h11 perception node (identical in Sim & Real).

Subscribes:
  - /camera/color/image_raw (sensor_msgs/Image)
  - /camera/color/camera_info (sensor_msgs/CameraInfo, optional; falls back to intrinsics_file)
  - /atom/wrist/fine_adjust_target (std_msgs/String JSON: {"active": bool, "odom_pose": [x,y,yaw]})
Publishes:
  - /atom/wrist/tag_detections (std_msgs/String JSON with exact source ROS header timestamp;
    unstamped images are rejected rather than fabricated with current clock time)
  - /fine_adjust/goal_correction (geometry_msgs/PoseStamped in odom frame for atom_base/fine_adjust_server)
"""
import json
from pathlib import Path
import threading

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .common import detect_apriltags_36h11, yaw_to_quat


def _image_msg_to_gray(msg: Image) -> np.ndarray:
    enc = msg.encoding.lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8).copy()
    if enc in ('rgb8', 'bgr8'):
        arr = raw.reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(arr, cv2.COLOR_RGB2GRAY if enc == 'rgb8' else cv2.COLOR_BGR2GRAY)
    if enc in ('mono8', '8uc1'):
        return raw.reshape(msg.height, msg.width)
    if enc in ('rgba8', 'bgra8'):
        arr = raw.reshape(msg.height, msg.width, 4)
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2GRAY if enc == 'rgba8' else cv2.COLOR_BGRA2GRAY)
    raise ValueError(f'Unsupported image encoding: {msg.encoding}')


class WristPerceptionNode(Node):
    def __init__(self):
        super().__init__('atom_wrist_perception')
        share = Path(get_package_share_directory('atom_mobile_manip'))
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('intrinsics_file', str(share / 'config/wrist_intrinsics_provisional.json'))
        self.declare_parameter('tag_size_m', 0.040)

        intr_path = Path(self.get_parameter('intrinsics_file').value)
        self.K = np.array(json.loads(intr_path.read_text())['K'], dtype=np.float64)
        self.tag_size_m = float(self.get_parameter('tag_size_m').value)

        self.lock = threading.Lock()
        self.fine_target_odom = None  # (x, y, yaw) locked pre-dock odom goal while fine_adjust active
        self.seq = 0

        self.det_pub = self.create_publisher(String, '/atom/wrist/tag_detections', 10)
        self.corr_pub = self.create_publisher(PoseStamped, '/fine_adjust/goal_correction', 10)

        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self._on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self._on_info, qos_profile_sensor_data)
        self.create_subscription(String, '/atom/wrist/fine_adjust_target', self._on_fine_target, 10)
        self.create_timer(0.10, self._tick_fine_correction)
        self.get_logger().info('atom_wrist_perception ready (AprilTag 36h11)')

    def _on_info(self, msg: CameraInfo):
        if len(msg.k) == 9 and msg.k[0] > 0.0 and msg.k[4] > 0.0:
            with self.lock:
                self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def _on_fine_target(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            if data.get('active') and len(data.get('odom_pose', [])) == 3:
                self.fine_target_odom = tuple(float(v) for v in data['odom_pose'])
            else:
                self.fine_target_odom = None

    def _tick_fine_correction(self):
        with self.lock:
            tgt = self.fine_target_odom
        if tgt is None:
            return
        ps = PoseStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = 'odom'
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = tgt[0], tgt[1], 0.0
        qx, qy, qz, qw = yaw_to_quat(tgt[2])
        ps.pose.orientation.x, ps.pose.orientation.y = qx, qy
        ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
        self.corr_pub.publish(ps)

    def _on_image(self, msg: Image):
        # Strictly reject unstamped images rather than fabricating current clock time.
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        if stamp_ns <= 0:
            self.get_logger().warn('Dropping unstamped wrist image (header.stamp <= 0)',
                                   throttle_duration_sec=5.0)
            return
        try:
            gray = _image_msg_to_gray(msg)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Image decode failed: {exc}', throttle_duration_sec=5.0)
            return
        with self.lock:
            K = self.K.copy()
            self.seq += 1
            seq = self.seq
        obs = detect_apriltags_36h11(gray, K, tag_size_m=self.tag_size_m)
        payload = dict(
            seq=seq,
            stamp_ns=stamp_ns,
            rx_stamp_ns=self.get_clock().now().nanoseconds,
            frame_id=msg.header.frame_id,
            camera_K=K.tolist(),
            visible_ids=[o['id'] for o in obs],
            observations=obs,
        )
        self.det_pub.publish(String(data=json.dumps(payload)))


def main(args=None):
    rclpy.init(args=args)
    node = WristPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
