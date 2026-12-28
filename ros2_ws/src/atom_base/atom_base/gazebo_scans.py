"""Combine the two synchronised horizontal slices of tracer_harmonic.xacro.

These are projected ranges from the two Gazebo GPU lidars, not a model of
a physical scanner. This input adapter never publishes or enables motion.
"""
from dataclasses import dataclass
import math

from .measurements import fresh, front_minimum, timestamp


def configure_gazebo_pair(node, *, topic='/scan', required=True):
    """Only the Gazebo launch opts in. Other drivers retain their own scan."""
    from rcl_interfaces.msg import ParameterDescriptor
    option = node.declare_parameter('gazebo_scan_pair', False, ParameterDescriptor(read_only=True))
    if not option.value:
        return None
    if not node.get_parameter('use_sim_time').value or topic != '/scan' or not required:
        raise ValueError('Gazebo scan pair requires simulated time and mandatory /scan')
    return GazeboScanPair()


@dataclass(frozen=True)
class Reading:
    stamp_ns: int
    seen: float
    distance: float


# Discard clearance immediately. None instead means pending, with no refresh.
HOLD = Reading(0, -math.inf, 0.0)


def _matches_slice(msg, lower):
    return (msg.header.frame_id == ('sim_scan_low' if lower else 'sim_scan')
            and len(msg.ranges) == 141
            and math.isclose(msg.angle_min, -.6143, abs_tol=1e-7)
            and math.isclose(msg.angle_max, .6143, abs_tol=1e-7)
            and math.isclose(msg.angle_increment, 1.2286 / 140, abs_tol=1e-8)
            and math.isclose(msg.range_min, .05, abs_tol=1e-7)
            and math.isclose(msg.range_max, 12., abs_tol=1e-7))


class GazeboScanPair:
    """One pending sample and one timestamp floor, serialised by the owner.

    Never combine different exposures. A close or invalid slice blocks on
    arrival. Only a complete newer observation can clear a hold. A single
    clear slice cannot renew the previous pair's age on either clock.
    """

    def __init__(self):
        self.latest_ns = 0
        self.pending = None

    def observe(self, msg, lower, *, now_ns, seen, timeout, stop_dist):
        stamp = timestamp(msg.header.stamp)
        prior, self.pending = self.pending, None
        if not fresh(stamp, now_ns, timeout) or stamp < self.latest_ns:
            return HOLD
        newer = stamp > self.latest_ns
        self.latest_ns = stamp
        if (not math.isfinite(seen) or not math.isfinite(stop_dist) or stop_dist <= 0
                or not _matches_slice(msg, lower)):
            return HOLD
        distance = front_minimum(msg)
        if distance is None:
            return HOLD
        if newer:
            self.pending = (lower, seen, distance)
            # An unfinished older pair means a missing sample.
            return HOLD if prior is not None or distance < stop_dist else None
        if prior is None or prior[0] == lower or not 0 <= seen - prior[1] < timeout:
            return HOLD
        return Reading(stamp, prior[1], min(prior[2], distance))
