#!/usr/bin/env python3
"""Detect one ArUco tag in the RealSense colour image and publish where the BASE should go.

  in   /camera/color/image_raw + /camera/color/camera_info     (realsense2_camera node)
       TF  base_link <- camera optical frame                    (external calibrated TF at capture time)
  out  /tag_pose/camera      PoseStamped  tag in the camera optical frame   (for the arm servo)
       /tag_pose/base_link   PoseStamped  tag in base_link                  (debug)
       /fine_adjust/goal_correction  PoseStamped (base_link)  desired base pose, continuously

The desired base pose is defined relative to the tag on the floor plane:
  heading h  = the tag axis `tag_heading_axis` projected on the floor (which way the "front" of
               the bench points, i.e. towards the aisle);  for a tag glued on a vertical surface
               facing the aisle use 'z' (the tag normal), for a tag lying flat use 'x' or 'y'
  goal xy    = tag_xy + desired_distance * h + lateral_offset * perp(h)
  goal yaw   = facing the tag (-h) + yaw_offset
Because the TF is looked up at the image timestamp, the arm may move while this runs.
"""
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from message_filters import Subscriber, TimeSynchronizer
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from .geom import mat_to_pose, pose_to_mat, yaw_to_quat


class TagDetector:
    def __init__(self, dict_name, marker_id, size_m):
        if not math.isfinite(size_m) or size_m <= 0:
            raise ValueError('Expected a positive measured black edge length in metres')
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
        if marker_id not in range(len(dictionary.bytesList)):
            raise ValueError('Marker outside dictionary')
        self.id = marker_id
        s = size_m / 2.0
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
        self._detect = self._detector(dictionary, audit=False)
        self._audit = self._detector(dictionary, audit=True)

    @staticmethod
    def _detector(dictionary, audit):
        modern = hasattr(cv2.aruco, 'ArucoDetector')
        p = cv2.aruco.DetectorParameters() if modern else cv2.aruco.DetectorParameters_create()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        if audit:
            # Match the dense-rack search in atom_xarm_sim without depending on
            # arm simulation at runtime. This pass may veto, never supply a pose.
            p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
            p.minMarkerDistanceRate = 0.01
            p.minCornerDistanceRate = 0.02
            p.minMarkerPerimeterRate = 0.01
        if modern:
            return cv2.aruco.ArucoDetector(dictionary, p).detectMarkers
        return lambda img: cv2.aruco.detectMarkers(img, dictionary, parameters=p)

    def _matches(self, detector, gray):
        corners, ids, _ = detector(gray)
        if ids is None or len(corners) != ids.size:
            return []
        return [c.reshape(4, 2).astype(np.float32) for c,t in zip(corners, ids.ravel())
                if int(t) == self.id]

    def __call__(self, gray, K, dist):
        matches = self._matches(self._detect, gray)
        if len(matches) != 1:
            return None
        img = matches[0]
        confirm = self._matches(self._audit, gray)
        # Nested responses may describe the same physical square. A spatially
        # separate copy invalidates this target, even if only one pass saw it.
        if not confirm or not np.isfinite(img).all() or cv2.contourArea(img) <= 0:
            return None
        centre = tuple(map(float,img.mean(axis=0)))
        for other in confirm:
            if (not np.isfinite(other).all() or cv2.contourArea(other) <= 0 or
                    cv2.pointPolygonTest(other,centre,False) < 0 or
                    cv2.pointPolygonTest(img,tuple(map(float,other.mean(axis=0))),False) < 0):
                return None
        ok, rvec, tvec = cv2.solvePnP(self.obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok or not np.isfinite(rvec).all() or not np.isfinite(tvec).all() or tvec.ravel()[2] <= 0:
            return None
        T = np.eye(4)
        T[:3, :3] = cv2.Rodrigues(rvec)[0]
        T[:3, 3] = tvec.ravel()
        return T


def valid_stamp(stamp):
    return (stamp.sec >= 0 and 0 <= stamp.nanosec < 1_000_000_000
            and (stamp.sec > 0 or stamp.nanosec > 0))


class CaptureSubscriber(Subscriber):
    """Reject invalid ROS times before the synchronizer acquires its lock."""

    def signalMessage(self, msg):
        stamp = msg.header.stamp
        if valid_stamp(stamp):
            age = (self.node.get_clock().now() - Time.from_msg(stamp)).nanoseconds
            if 0 <= age < self.node.max_age_ns:
                super().signalMessage(msg)


def camera_parameters(image, info):
    """Only raw, full-frame pinhole inputs paired at the exposure timestamp."""
    bpp = {'mono8': 1, 'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4}.get(image.encoding)
    if (not bpp or image.step < image.width * bpp or image.step % bpp or
            len(image.data) != image.height * image.step):
        return None
    if (not image.header.frame_id.strip() or image.header.frame_id.startswith('/') or
            image.header.frame_id != info.header.frame_id or
            image.header.stamp != info.header.stamp or
            (image.width,image.height) != (info.width,info.height) or
            not image.width or not image.height or info.binning_x > 1 or info.binning_y > 1):
        return None
    roi = info.roi
    if (roi.x_offset or roi.y_offset or roi.do_rectify or
            (roi.width,roi.height) not in ((0,0),(info.width,info.height))):
        return None
    if info.distortion_model not in ('', 'plumb_bob', 'rational_polynomial'):
        return None
    if ((not info.distortion_model and any(info.d)) or
            (info.distortion_model == 'rational_polynomial' and len(info.d) != 8) or
            (info.distortion_model != 'rational_polynomial' and len(info.d) not in (0, 4, 5))):
        return None
    K = np.array(info.k, float).reshape(3, 3)
    dist = np.asarray(info.d, float) if len(info.d) else np.zeros(5)
    if (not np.isfinite(K).all() or not np.isfinite(dist).all() or K[0,0]<=0 or K[1,1]<=0 or
            not np.array_equal(K[2], [0,0,1]) or K[0,1]!=0 or K[1,0]!=0):
        return None
    return K,dist


class TagGoalPublisher(Node):

    def __init__(self):
        super().__init__('tag_goal_publisher')
        self.declare_parameters('', [
            ('image_topic', '/camera/color/image_raw'),
            ('camera_info_topic', '/camera/color/camera_info'),
            ('base_frame', 'base_link'),
            ('aruco_dict', 'DICT_APRILTAG_36h11'),
            ('marker_id', 0),
            ('tag_size_m', 0.040),
            ('tag_heading_axis', 'z'),       # 'x','y','z','-x','-y','-z' : tag axis pointing towards the aisle
            ('desired_distance', 0.50),      # m  base_link origin this far in front of the tag
            ('lateral_offset', 0.0),         # m  +left of the tag heading
            ('yaw_offset_deg', 0.0),         # deg added to "facing the tag"
            ('min_range', 0.15), ('max_range', 3.0),
            ('tf_timeout_s', 0.1),
            ('data_timeout_s', 0.5),  # same default as fine_adjust_server
        ])
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.base_frame = g('base_frame')
        self.det = TagDetector(g('aruco_dict'), int(g('marker_id')), float(g('tag_size_m')))
        axis = g('tag_heading_axis')
        self.axis_sign = -1.0 if axis.startswith('-') else 1.0
        self.axis_idx = 'xyz'.index(axis.strip('-'))
        self.d, self.lat = float(g('desired_distance')), float(g('lateral_offset'))
        self.yaw_off = math.radians(float(g('yaw_offset_deg')))
        self.rng = (float(g('min_range')), float(g('max_range')))
        self.tf_timeout = rclpy.duration.Duration(seconds=float(g('tf_timeout_s')))

        self.bridge = CvBridge()
        self.last_capture_ns = 0
        self.max_age_ns = int(g('data_timeout_s') * 1e9)
        if self.max_age_ns <= 0:
            raise ValueError('Expected positive data timeout')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub_cam = self.create_publisher(PoseStamped, '/tag_pose/camera', 10)
        self.pub_base = self.create_publisher(PoseStamped, '/tag_pose/base_link', 10)
        self.pub_goal = self.create_publisher(PoseStamped, '/fine_adjust/goal_correction', 10)
        self.image_sub = CaptureSubscriber(self, Image, g('image_topic'),
                                           qos_profile=qos_profile_sensor_data)
        self.info_sub = CaptureSubscriber(self, CameraInfo, g('camera_info_topic'),
                                          qos_profile=qos_profile_sensor_data)
        self.pairs = TimeSynchronizer([self.image_sub, self.info_sub], queue_size=5)
        self.pairs.registerCallback(self.on_image)
        self.n_img = self.n_det = 0
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'looking for {g("aruco_dict")} id {g("marker_id")} ({g("tag_size_m")*1000:.0f} mm)')

    def report(self):
        self.get_logger().info(f'{self.n_img} images, tag seen in {self.n_det}', throttle_duration_sec=4.9)
        self.n_img = self.n_det = 0

    def on_image(self, msg, info):
        self.n_img += 1
        if not valid_stamp(msg.header.stamp):
            return
        stamp = Time.from_msg(msg.header.stamp)
        if (stamp.nanoseconds <= self.last_capture_ns or
                not 0 <= (self.get_clock().now()-stamp).nanoseconds < self.max_age_ns):
            return
        self.last_capture_ns = stamp.nanoseconds
        params = camera_parameters(msg, info)
        if params is None:
            return
        try:
            gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
            if gray.shape != (msg.height,msg.width):
                return
            T_ct = self.det(gray, *params)
        except (CvBridgeError, cv2.error, ValueError, TypeError) as e:
            self.get_logger().warn(f'Invalid Tag frame: {e}', throttle_duration_sec=2.0)
            return
        if T_ct is None or not 0 <= (self.get_clock().now()-stamp).nanoseconds < self.max_age_ns:
            return
        rng = float(np.linalg.norm(T_ct[:3, 3]))
        if not (self.rng[0] <= rng <= self.rng[1]):
            return
        self.n_det += 1
        cam = PoseStamped()
        cam.header = msg.header
        cam.pose = mat_to_pose(T_ct)
        self.pub_cam.publish(cam)

        try:
            ts = self.tf_buffer.lookup_transform(self.base_frame, msg.header.frame_id,
                                                 stamp, timeout=self.tf_timeout)
        except TransformException as e:
            self.get_logger().warn(f'No capture-time TF: {e}', throttle_duration_sec=2.0)
            return
        if (ts.header.frame_id != self.base_frame or ts.child_frame_id != msg.header.frame_id or
                ts.header.stamp != msg.header.stamp or
                not 0 <= (self.get_clock().now()-stamp).nanoseconds < self.max_age_ns):
            return
        q = ts.transform.rotation
        if not math.isclose(math.hypot(q.x,q.y,q.z,q.w),1.,abs_tol=1e-6):
            return
        T_bt = pose_to_mat(ts.transform) @ T_ct
        if not np.isfinite(T_bt).all():
            return
        base = PoseStamped()
        base.header.stamp, base.header.frame_id = msg.header.stamp, self.base_frame
        base.pose = mat_to_pose(T_bt)
        self.pub_base.publish(base)

        # desired base pose on the floor plane (offsets re-read every frame so `ros2 param set` works live)
        self.d = float(self.get_parameter('desired_distance').value)
        self.lat = float(self.get_parameter('lateral_offset').value)
        self.yaw_off = math.radians(float(self.get_parameter('yaw_offset_deg').value))
        if not all(math.isfinite(v) for v in (self.d, self.lat, self.yaw_off)):
            return
        h = self.axis_sign * T_bt[:2, self.axis_idx]
        n = np.linalg.norm(h)
        if n < 0.2:   # axis nearly vertical -> heading undefined
            self.get_logger().warn('tag heading axis is nearly vertical; check tag_heading_axis', throttle_duration_sec=5.0)
            return
        h /= n
        perp = np.array([-h[1], h[0]])
        gxy = T_bt[:2, 3] + self.d * h + self.lat * perp
        gyaw = math.atan2(-h[1], -h[0]) + self.yaw_off
        if not np.isfinite(gxy).all() or not math.isfinite(gyaw):
            return
        goal = PoseStamped()
        goal.header.stamp, goal.header.frame_id = msg.header.stamp, self.base_frame
        goal.pose.position.x, goal.pose.position.y = float(gxy[0]), float(gxy[1])
        goal.pose.orientation = yaw_to_quat(gyaw)
        self.pub_goal.publish(goal)


def main(args=None):
    rclpy.init(args=args)
    node = TagGoalPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
