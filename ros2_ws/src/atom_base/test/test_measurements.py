"""Pure checks. No node, serial device or motion publisher."""
from json import dumps
from types import SimpleNamespace

import pytest

from atom_base.measurements import ControlState, fresh, front_minimum, timestamp, valid_frame


def message(**kwargs):
    s = dict(stamp_ns=500, enabled=True, stopped=False, owner='fine', v=0., w=0.)
    s.update(kwargs)
    return dumps(s)


def test_state_requires_unique_typed_fields():
    good = message()
    assert ControlState.parse(good) == ControlState(500, 'fine', True, False, 0., 0.)
    assert ControlState.parse(good[:-1]+', "owner":"fine"}') is None
    assert ControlState.parse('{}') is None
    assert ControlState.parse('invalid') is None
    assert ControlState.parse('[]') is None


@pytest.mark.parametrize('fields', [
    dict(enabled=1), dict(enabled='false'), dict(stopped=0), dict(stopped=None),
    dict(stamp_ns=0), dict(stamp_ns=True), dict(stamp_ns=100.), dict(owner='arm'),
    dict(v=float('nan')), dict(w=float('inf')), dict(w=True), dict(v='0'),
])
def test_invalid_control_state(fields):
    assert ControlState.parse(message(**fields)) is None


@pytest.mark.parametrize('seconds,nanoseconds', [(0,0),(-1,0),(1,-1),(1,10**9)])
def test_no_latest_sentinel_or_invalid_time(seconds,nanoseconds):
    stamp = SimpleNamespace(sec=seconds,nanosec=nanoseconds)
    assert timestamp(stamp) is None
    assert not fresh(timestamp(stamp), 0, .5)


def test_lease_expires_at_boundary_and_clock_reversal():
    assert fresh(100, 100, .5)
    assert fresh(100, 500_000_099, .5)
    assert not fresh(100, 500_000_100, .5)
    assert not fresh(100, 99, .5)
    assert not fresh(100, 110, float('inf'))
    assert not valid_frame('')
    assert not valid_frame('base link')
    assert not valid_frame('/base_link')


def lidar(**kwargs):
    data = dict(header=SimpleNamespace(frame_id='base_scan'),ranges=[2.]*41,angle_min=-.65,
                angle_max=.65,angle_increment=.0325,range_min=.05,range_max=10.)
    data.update(kwargs)
    return SimpleNamespace(**data)


@pytest.mark.parametrize('fields', [
    dict(ranges=[]), dict(ranges=[2.]*10), dict(ranges=[float('inf')]*41), dict(angle_increment=0.),
    dict(angle_increment=-.01), dict(angle_max=.01), dict(angle_min=float('nan')),
    dict(range_min=-1), dict(range_min=11.), dict(range_max=float('inf')),
    dict(header=SimpleNamespace(frame_id='')),
])
def test_unknown_lidar_never_proves_clear(fields):
    assert front_minimum(lidar(**fields)) is None


def test_front_returns_include_minimum_and_close_negative_infinity():
    s = lidar()
    assert front_minimum(s) == 2.
    s.ranges[0] = .05
    assert front_minimum(s) == 2.
    s.ranges[20] = .05
    assert front_minimum(s) == .05
    s.ranges[20] = float('-inf')
    assert front_minimum(s) is None
    s.ranges[20] = float('nan')
    assert front_minimum(s) is None
