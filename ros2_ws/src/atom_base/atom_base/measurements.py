"""Shared input checks for the velocity gate and odom-anchored fine adjustment.

Only observation metadata is interpreted here. Nothing can publish or request
motion. A recent velocity command does not establish that the base is parked.
"""
from dataclasses import dataclass
import json
import math


def timestamp(stamp):
    """Return a positive acquisition time in ns. Zero is TF's latest sentinel."""
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return None
    return stamp.sec * 1_000_000_000 + stamp.nanosec or None


def fresh(stamp_ns, now_ns, timeout_s):
    return (type(stamp_ns) is int and stamp_ns > 0 and math.isfinite(timeout_s)
            and 0 <= now_ns - stamp_ns < timeout_s*1e9)


def valid_frame(frame):
    return bool(frame) and not frame.startswith('/') and not any(c.isspace() for c in frame)


def valid_geometry(point, quat):
    return (all(math.isfinite(v) for v in (point.x, point.y, point.z))
            and math.isclose(math.hypot(quat.x, quat.y, quat.z, quat.w), 1., abs_tol=1e-6))


def valid_tf(ts, parent, child):
    return (ts.header.frame_id == parent and ts.child_frame_id == child
            and valid_geometry(ts.transform.translation, ts.transform.rotation))


def _unique_fields(fields):
    result = dict(fields)
    if len(result) != len(fields):
        raise ValueError('Duplicate field in control state')
    return result


@dataclass(frozen=True)
class ControlState:
    stamp_ns: int
    owner: str
    enabled: bool
    stopped: bool
    v: float
    w: float

    @classmethod
    def parse(cls, raw):
        """Require the state emitted by velocity_gate, including publication time."""
        try:
            data = json.loads(raw, object_pairs_hook=_unique_fields)
            if (not isinstance(data, dict) or data['owner'] not in ('nav', 'fine')
                    or type(data['stamp_ns']) is not int or data['stamp_ns'] <= 0
                    or type(data['enabled']) is not bool or type(data['stopped']) is not bool
                    or any(type(data[k]) not in (int, float) or not math.isfinite(data[k])
                           for k in ('v', 'w'))):
                return None
            return cls(data['stamp_ns'], data['owner'], data['enabled'], data['stopped'],
                       data['v'], data['w'])
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError):
            return None


def front_minimum(scan):
    """Minimum finite front return in metres, or None if clearance is unknown.

    The existing +/-30 degree check needs that whole arc. Some drivers set
    angle_max one sample beyond the last measurement. Check actual coverage
    using the array, not that convention. A too-close reading is never clear.
    """
    start, end, inc = scan.angle_min, scan.angle_max, scan.angle_increment
    lo, hi = scan.range_min, scan.range_max
    if (not valid_frame(scan.header.frame_id) or not scan.ranges
            or not all(math.isfinite(v) for v in (start, end, inc, lo, hi))
            or inc <= 0 or lo < 0 or hi <= lo):
        return None
    last = start + inc * (len(scan.ranges)-1)
    arc = math.radians(30.)
    if (start > -arc+1e-6 or last < arc-1e-6 or end < arc-1e-6
            or abs(last-end) > inc+1e-6):
        return None
    nearest = math.inf
    for i, r in enumerate(scan.ranges):
        if abs(start+i*inc) > arc+1e-6:
            continue
        if math.isnan(r) or r < lo:
            return None
        if r <= hi:
            nearest = min(r, nearest)
    return nearest if math.isfinite(nearest) else None
