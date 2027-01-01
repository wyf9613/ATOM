"""Only base command publisher. Source changes disarm; reset never resumes motion."""
import json
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from .gazebo_scans import HOLD, configure_gazebo_pair
from .measurements import fresh, front_minimum, timestamp
from .velocity_policy import VelocityPolicy


class VelocityGate(Node):
    # Under use_sim_time, conservatively lag published control_state stamp_ns by 20 ms
    # (strictly post-enable and strictly monotonic) to avoid cross-process /clock DDS races
    # without relaxing atom_base.measurements.fresh(). Real hardware (use_sim_time=False) uses exact now.
    SIM_CLOCK_SKEW_GUARD_NS = 20_000_000

    def __init__(self):
        super().__init__('base_velocity_gate')
        self.declare_parameter('require_scan', True)
        self.declare_parameter('stop_dist', 0.40)
        self.scan_stamp_ns = 0
        self._last_status_stamp_ns = 0
        self._last_status_state = None
        self._state_change_ns = 0
        self.policy = VelocityPolicy(require_scan=self.get_parameter('require_scan').value)
        self.scan_pair = configure_gazebo_pair(self, required=self.policy.require_scan)
        self.pub = self.create_publisher(Twist, '/atom/base/cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.stopped_pub = self.create_publisher(Bool, '/atom/safety/stopped', latched)
        self.legacy_pub = self.create_publisher(Bool, '/estop_state', latched)
        self.status_pub = self.create_publisher(String, '/atom/base/control_state', latched)
        self.create_subscription(Twist, '/atom/base/nav_cmd_vel', lambda m: self.command('nav', m), 10)
        self.create_subscription(Twist, '/atom/base/fine_cmd_vel', lambda m: self.command('fine', m), 10)
        self.create_subscription(Bool, '/atom/safety/stop', self.stop, 10)
        self.create_subscription(Bool, '/estop', self.stop, 10)
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        if self.scan_pair is not None:
            self.create_subscription(LaserScan, '/scan_low', lambda m: self.scan(m, lower=True),
                                     qos_profile_sensor_data)
        self.create_service(Trigger, '/atom/safety/reset', self.reset)
        self.create_service(SetBool, '/atom/base/select_fine_adjust', self.select)
        self.create_service(SetBool, '/atom/base/enable', self.enable)
        self.create_timer(0.05, self.tick)

    def command(self, source, msg):
        # Reject unsupported lateral / non-planar commands rather than silently dropping them.
        if any(v != 0.0 for v in (msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y)):
            self.policy.stop()
        else:
            self.policy.receive(source, msg.linear.x, msg.angular.z, time.monotonic())

    def stop(self, msg):
        if msg.data:
            self.policy.stop()
            self._state_change_ns = self.get_clock().now().nanoseconds
            self.tick()

    def reset(self, req, resp):
        self.policy.reset()
        self._state_change_ns = self.get_clock().now().nanoseconds
        resp.success, resp.message = True, 'Stop reset; base remains disabled, select owner then enable explicitly'
        self.tick()
        return resp

    def select(self, req, resp):
        self.policy.select('fine' if req.data else 'nav')
        self._state_change_ns = self.get_clock().now().nanoseconds
        resp.success, resp.message = True, 'Source selected; base disabled and buffered commands cleared'
        return resp

    def enable(self, req, resp):
        resp.success = self.policy.enable(req.data)
        if resp.success:
            self._state_change_ns = self.get_clock().now().nanoseconds
        resp.message = 'Updated; a fresh command is required' if resp.success else 'Reset software stop first'
        return resp

    def scan(self, msg, *, lower=False):
        # Neither front slice covers reverse or side-swept clearance.
        if self.scan_pair is not None:
            limit = self.get_parameter('stop_dist').value
            result = self.scan_pair.observe(
                msg, lower, now_ns=self.get_clock().now().nanoseconds, seen=time.monotonic(),
                timeout=self.policy.scan_timeout, stop_dist=limit)
            if result is HOLD:
                self.policy.obstacle = True
            elif result is not None:
                self.scan_stamp_ns = result.stamp_ns
                self.policy.scan_seen = result.seen
                self.policy.obstacle = result.distance < limit
            return
        stamp = timestamp(msg.header.stamp)
        if (not fresh(stamp, self.get_clock().now().nanoseconds, self.policy.scan_timeout)
                or stamp <= self.scan_stamp_ns):
            self.policy.obstacle = True
            return
        self.scan_stamp_ns = stamp
        distance = front_minimum(msg)
        if distance is None:
            self.policy.obstacle = True
            return
        self.policy.scan_seen = time.monotonic()
        self.policy.obstacle = distance < self.get_parameter('stop_dist').value

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if not fresh(self.scan_stamp_ns, now, self.policy.scan_timeout):
            self.policy.obstacle = True
        msg = Twist()
        msg.linear.x, msg.angular.z = self.policy.output(time.monotonic())
        self.pub.publish(msg)
        stopped = Bool(data=self.policy.stopped)
        self.stopped_pub.publish(stopped)
        self.legacy_pub.publish(stopped)
        use_sim = bool(self.get_parameter('use_sim_time').value)
        skew_guard = getattr(self, 'SIM_CLOCK_SKEW_GUARD_NS', 20_000_000)
        pub_ns = (now - skew_guard) if (use_sim and now > skew_guard) else now
        state_key = (self.policy.stopped, self.policy.enabled, self.policy.source)
        last_ns = getattr(self, '_last_status_stamp_ns', 0)
        last_state = getattr(self, '_last_status_state', None)
        change_ns = getattr(self, '_state_change_ns', 0)
        if self.policy.stopped or not self.policy.enabled:
            if pub_ns > last_ns or state_key != last_state or self.policy.stopped:
                emit_ns = pub_ns if pub_ns > last_ns else now
                self._last_status_stamp_ns = max(last_ns, emit_ns)
                self._last_status_state = state_key
                self.status_pub.publish(String(data=json.dumps({
                    'stamp_ns': emit_ns, 'stopped': self.policy.stopped, 'enabled': self.policy.enabled,
                    'owner': self.policy.source, 'v': msg.linear.x, 'w': msg.angular.z,
                    'scope': 'base output and integrated gripper; no physical arm driver started',
                })))
        elif pub_ns > last_ns and (not use_sim or pub_ns > change_ns):
            self._last_status_stamp_ns = pub_ns
            self._last_status_state = state_key
            self.status_pub.publish(String(data=json.dumps({
                'stamp_ns': pub_ns, 'stopped': self.policy.stopped, 'enabled': self.policy.enabled,
                'owner': self.policy.source, 'v': msg.linear.x, 'w': msg.angular.z,
                'scope': 'base output and integrated gripper; no physical arm driver started',
            })))


def main(args=None):
    rclpy.init(args=args)
    node = VelocityGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.policy.stop()
        if rclpy.ok():
            node.tick()
        node.destroy_node()
        rclpy.try_shutdown()
