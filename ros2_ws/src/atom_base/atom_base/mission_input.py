"""Shared validation for the existing mission bridge and manager, without ROS I/O."""
import json
import math


def _unique(fields):
    obj = dict(fields)
    if len(obj) != len(fields):
        raise ValueError('duplicate mission command field')
    return obj


def decode(data):
    """Preserve the difference between an absent ticket and an invalid one."""
    raw = json.loads(data, object_pairs_hook=_unique)
    if not isinstance(raw, dict):
        raise ValueError('command must be an object')
    return raw


def parse_point(raw):
    if not isinstance(raw, dict):
        raise ValueError('point must be an object')
    point = {}
    for key in ('x', 'y', 'yaw', 'wait'):
        value = raw[key] if key in ('x', 'y') else raw.get(key, 0.0)
        if isinstance(value, bool):
            raise ValueError('boolean coordinate or wait')
        number = float(value)
        if not math.isfinite(number) or (key == 'wait' and number < 0):
            raise ValueError('coordinates must be finite and wait nonnegative')
        point[key] = number
    point['label'] = str(raw.get('label', ''))
    return point


def route_points(raw):
    if not isinstance(raw, list) or not raw:
        raise ValueError('route needs a nonempty list of points')
    points = []
    for value in raw:
        if isinstance(value, dict) and ('request_id' in value or 'issued_ns' in value):
            raise ValueError('request_id and issued_ns belong to the route')
        points.append(parse_point(value))
    return points


def ticket_fields(raw):
    """Validate structure only. The mission clock owns freshness and duplicate rejection."""
    if 'request_id' not in raw and 'issued_ns' not in raw:
        return {}
    request, issued, label = raw.get('request_id'), raw.get('issued_ns'), raw.get('label')
    if (not isinstance(request, str) or not request.strip() or request != request.strip()
            or type(issued) is not int or issued <= 0
            or not isinstance(label, str) or not label.strip()):
        raise ValueError('expected request_id, integer issued_ns and label together')
    return {'request_id': request, 'issued_ns': issued}
