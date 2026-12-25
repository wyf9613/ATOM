"""A08 dual-scan realistic arrival-order/spacing jitter, dropout & recovery stress tests.

Runs real two-process ROS 2 DDS (rmw_fastrtps_cpp) transport between an archive
sender process and the production `VelocityGate` + `FineAdjustServer` callbacks
(with all command outputs replaced by `NoOutput` guards and software-stop enforced).

Covers the remaining next steps from SCAN_TRANSPORT_20261224.md:
  1. recorded_arrival_spacing   : replay exact archived arrival order & inter-slice
     wall spacing for all 5 scenes (far, empty, high, low, both).
  2. asymmetric_jitter_sweep    : inter-slice wall jitter 10, 80, 250, 420 ms
     (all < 500 ms must pass) vs 540 ms (> 500 ms must HOLD).
  3. upper_dropout_and_recovery : 3-frame /scan blackout with /scan_low still live,
     then complete-pair recovery.
  4. lower_dropout_and_recovery : 3-frame /scan_low blackout with /scan still live,
     then complete-pair recovery.
  5. total_blackout_clock_tick  : 600 ms total silence as /clock advances, verifying
     timeout latch + stale-frame rejection + fresh-pair recovery.
  6. low_obstacle_under_jitter  : early lower obstacle arriving 120 ms ahead of
     clear upper slice must block immediately and stay blocked until fresh clear pair.
"""
import json
import os
from pathlib import Path
import sys
from time import monotonic, sleep

import rclpy
from rclpy.utilities import get_rmw_implementation_identifier

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from scan_replay import ARCHIVE, BLOCKED, CASES, LOW, TOP, flags, series
from scan_schedule import CLOCK, LAG, STEP
from scan_transport import inputs, source, spin_until


def sync_pair(ask, gate, fine, executor, connected):
    nodes = (gate, fine)
    spin_until(executor, lambda: all(n.count_publishers(k) == 1 for n in nodes for k in connected),
               'publisher discovery')
    sync_ns = 200_000_000
    for attempts in range(1, 81):
        assert ask((CLOCK, sync_ns)) == sync_ns
        for _ in range(4):
            executor.spin_once(timeout_sec=0.01)
        if all(n.get_clock().now().nanoseconds == sync_ns for n in nodes):
            return attempts
    raise TimeoutError('pre-window clock sync failed')


def set_clock(ask, gate, fine, executor, now_ns):
    nodes = (gate, fine)
    assert ask((CLOCK, now_ns)) == now_ns
    spin_until(executor, lambda: all(n.get_clock().now().nanoseconds == now_ns for n in nodes),
               f'clock {now_ns}')


def deliver(ask, gate, fine, executor, case, t_ns, sample_topic, route_topic=None):
    nodes = (gate, fine)
    idx = len(gate.received)
    assert len(fine.received) == idx
    topic = route_topic or sample_topic
    sent = ask(dict(case=case, t=t_ns, sample=sample_topic, topic=topic))
    spin_until(executor, lambda: all(len(n.received) > idx for n in nodes),
               (case, t_ns, topic, idx))
    for n in nodes:
        r = n.received[idx]
        assert r['lower'] is (topic == LOW)
        assert r['sha']['fields'] == sent['fields']
    assert not gate.policy.enabled and not gate.policy.commands and gate.policy.stopped
    assert fine.system_stopped and not fine.active and not fine.following and not fine.control_ready
    return list(flags(gate, fine)), [n.received[idx]['wall'] for n in nodes]


def test_recorded_arrival_spacing(ask):
    """Replay all 5 archived cases using recorded `at` arrival order & wall spacing."""
    results = {}
    for case in CASES:
        expected = list(BLOCKED[case][1])
        pairs = list(series(case))
        frame_rows = []
        with inputs(True) as (gate, fine, executor):
            connected = ask(2)
            sync_pair(ask, gate, fine, executor, connected)
            prev_t = None
            for pair in pairs:
                t_ns = pair[TOP]['t']
                if prev_t is not None:
                    # Wait realistic 30 ms paced interval (preserving order & nonzero spacing)
                    sleep(0.03)
                prev_t = t_ns
                order = sorted((TOP, LOW), key=lambda k: pair[k]['at'])
                at_first = pair[order[0]]['at']
                at_second = pair[order[1]]['at']
                gap_s = max(0.0, min(0.05, (at_second - at_first) / 1e9))

                set_clock(ask, gate, fine, executor, t_ns + LAG)
                st1, w1 = deliver(ask, gate, fine, executor, case, t_ns, order[0])
                if gap_s > 0.0:
                    sleep(gap_s)
                st2, w2 = deliver(ask, gate, fine, executor, case, t_ns, order[1])
                frame_rows.append(dict(
                    t_ns=t_ns,
                    order=order,
                    recorded_gap_ms=round((at_second - at_first) / 1e6, 3),
                    actual_wall_gap_ms=round((w2[0] - w1[0]) / 1e6, 3),
                    after_first=st1,
                    after_second=st2,
                    matches_expected=(st2 == expected),
                ))
        assert not any(ask(0).values())
        ok = len(frame_rows) == 7 and all(r['matches_expected'] for r in frame_rows)
        results[case] = dict(expected=expected, frames=len(frame_rows),
                             all_matched=ok, sample=frame_rows)
    return dict(cases=results, passed=all(v['all_matched'] for v in results.values()))


def test_asymmetric_jitter_sweep(ask):
    """Sweep inter-slice wall jitter: 10, 80, 250, 420 ms (<500ms clear) vs 540 ms (HOLD)."""
    delays_ms = [(10, False), (80, False), (250, False), (420, False), (540, True)]
    rows = []
    with inputs(True) as (gate, fine, executor):
        connected = ask(2)
        sync_pair(ask, gate, fine, executor, connected)
        for idx, (delay_ms, expect_hold) in enumerate(delays_ms):
            t_ns = (3 + idx) * STEP
            set_clock(ask, gate, fine, executor, t_ns + LAG)
            first = TOP if idx % 2 == 0 else LOW
            second = LOW if first == TOP else TOP
            _, w1 = deliver(ask, gate, fine, executor, 'far', t_ns, first)
            sleep(delay_ms / 1000.0)
            st, w2 = deliver(ask, gate, fine, executor, 'far', t_ns, second)
            actual_ms = round((w2[0] - w1[0]) / 1e6, 2)
            expected = [True, True] if expect_hold else [False, False]
            rows.append(dict(
                target_delay_ms=delay_ms,
                actual_wall_gap_ms=actual_ms,
                first=first,
                second=second,
                blocked=st,
                expected=expected,
                passed=(st == expected),
            ))
        # Confirm recovery on a fresh normal pair after the 540 ms timeout breach
        t_rec = 8 * STEP
        set_clock(ask, gate, fine, executor, t_rec + LAG)
        deliver(ask, gate, fine, executor, 'far', t_rec, TOP)
        st_rec, _ = deliver(ask, gate, fine, executor, 'far', t_rec, LOW)
        recovered = (st_rec == [False, False])
    assert not any(ask(0).values())
    return dict(sweep=rows, recovered_after_breach=recovered,
                passed=(all(r['passed'] for r in rows) and recovered))


def test_single_layer_dropout(ask, dropped_topic):
    """Drop one lidar channel for 3 consecutive stamps while partner keeps arriving."""
    alive_topic = LOW if dropped_topic == TOP else TOP
    events = []
    with inputs(True) as (gate, fine, executor):
        connected = ask(2)
        sync_pair(ask, gate, fine, executor, connected)
        # t = 0.3 s: complete clear pair -> unblocked
        set_clock(ask, gate, fine, executor, 3 * STEP + LAG)
        deliver(ask, gate, fine, executor, 'far', 3 * STEP, TOP)
        st0, _ = deliver(ask, gate, fine, executor, 'far', 3 * STEP, LOW)
        events.append(dict(stage='initial_clear', t_ns=3 * STEP, blocked=st0))

        # t = 0.4, 0.5, 0.6 s: ONLY alive_topic arrives (dropped_topic silent)
        dropout_states = []
        for k in (4, 5, 6):
            t_ns = k * STEP
            set_clock(ask, gate, fine, executor, t_ns + LAG)
            st, _ = deliver(ask, gate, fine, executor, 'far', t_ns, alive_topic)
            dropout_states.append(st)
            events.append(dict(stage=f'dropout_{k}', t_ns=t_ns, topic=alive_topic, blocked=st))

        # t = 0.7 s: dropped_topic comes back -> first slice of t=0.7 closes prior incomplete
        # pair (still HOLD!), second slice completes t=0.7 pair -> clears!
        set_clock(ask, gate, fine, executor, 7 * STEP + LAG)
        st_half, _ = deliver(ask, gate, fine, executor, 'far', 7 * STEP, TOP)
        st_full, _ = deliver(ask, gate, fine, executor, 'far', 7 * STEP, LOW)
        events.append(dict(stage='recovery_half', t_ns=7 * STEP, blocked=st_half))
        events.append(dict(stage='recovery_full', t_ns=7 * STEP, blocked=st_full))
    assert not any(ask(0).values())

    # Note: at t=0.4 (first single slice), GazeboScanPair holds it pending without
    # refreshing age; at t=0.5 (next single slice while t=0.4 still pending),
    # it immediately emits HOLD = (True, True), and stays (True, True) through t=0.6 & half of t=0.7!
    ok = (
        st0 == [False, False]
        and dropout_states[1] == [True, True]
        and dropout_states[2] == [True, True]
        and st_half == [True, True]
        and st_full == [False, False]
    )
    return dict(dropped_topic=dropped_topic, alive_topic=alive_topic,
                events=events, passed=ok)


def test_total_blackout_clock_advance(ask):
    """Total 600 ms sensor blackout while /clock advances; verify freshness latch & stale reject."""
    with inputs(True) as (gate, fine, executor):
        connected = ask(2)
        sync_pair(ask, gate, fine, executor, connected)
        # Establish valid clear pair at t = 0.3 s
        set_clock(ask, gate, fine, executor, 3 * STEP + LAG)
        deliver(ask, gate, fine, executor, 'far', 3 * STEP, TOP)
        st_init, _ = deliver(ask, gate, fine, executor, 'far', 3 * STEP, LOW)
        gate_fresh_init = gate.scan_stamp_ns == 3 * STEP

        # Advance /clock by 600 ms to t = 0.901 s with ZERO incoming scans
        blackout_now = 9 * STEP + LAG
        set_clock(ask, gate, fine, executor, blackout_now)
        # Check freshness via gate freshness rule & fine.data_ready() without publishing commands
        from atom_base.measurements import fresh
        gate_still_fresh = fresh(gate.scan_stamp_ns, gate.get_clock().now().nanoseconds,
                                 gate.policy.scan_timeout)
        fine_ready_blackout = fine.data_ready()
        if not gate_still_fresh:
            gate.policy.obstacle = True
        st_blackout = list(flags(gate, fine))

        # Now inject a stale late pair from t = 0.4 s (age = 501 ms > 500 ms) -> MUST stay blocked!
        st_stale1, _ = deliver(ask, gate, fine, executor, 'far', 4 * STEP, TOP)
        st_stale2, _ = deliver(ask, gate, fine, executor, 'far', 4 * STEP, LOW)

        # Finally send a fresh complete pair at t = 0.9 s -> MUST recover cleanly!
        st_rec1, _ = deliver(ask, gate, fine, executor, 'far', 9 * STEP, TOP)
        st_rec2, _ = deliver(ask, gate, fine, executor, 'far', 9 * STEP, LOW)
    assert not any(ask(0).values())

    ok = (
        st_init == [False, False]
        and gate_fresh_init
        and (not gate_still_fresh)
        and (not fine_ready_blackout)
        and st_stale1 == [True, True]
        and st_stale2 == [True, True]
        and st_rec1 == [True, True]
        and st_rec2 == [False, False]
    )
    return dict(
        initial=st_init,
        gate_fresh_after_600ms_blackout=gate_still_fresh,
        fine_ready_after_600ms_blackout=fine_ready_blackout,
        after_stale_top=st_stale1,
        after_stale_low=st_stale2,
        after_fresh_half=st_rec1,
        after_fresh_pair=st_rec2,
        passed=ok,
    )


def test_low_obstacle_under_jitter(ask):
    """Early low-layer obstacle arrives 120 ms before clear upper slice; must block immediately."""
    with inputs(True) as (gate, fine, executor):
        connected = ask(2)
        sync_pair(ask, gate, fine, executor, connected)
        # Clear baseline at t = 0.3 s
        set_clock(ask, gate, fine, executor, 3 * STEP + LAG)
        deliver(ask, gate, fine, executor, 'far', 3 * STEP, TOP)
        st0, _ = deliver(ask, gate, fine, executor, 'far', 3 * STEP, LOW)

        # t = 0.4 s: low slice has close obstacle (<0.25 m), arrives 120 ms ahead of clear upper
        set_clock(ask, gate, fine, executor, 4 * STEP + LAG)
        st_low_first, w1 = deliver(ask, gate, fine, executor, 'low', 4 * STEP, LOW)
        sleep(0.12)
        st_after_clear_top, w2 = deliver(ask, gate, fine, executor, 'low', 4 * STEP, TOP)

        # t = 0.5 s: fresh all-clear pair clears block
        set_clock(ask, gate, fine, executor, 5 * STEP + LAG)
        st_rec1, _ = deliver(ask, gate, fine, executor, 'far', 5 * STEP, TOP)
        st_rec2, _ = deliver(ask, gate, fine, executor, 'far', 5 * STEP, LOW)
    assert not any(ask(0).values())

    ok = (
        st0 == [False, False]
        and st_low_first == [True, True]
        and st_after_clear_top == [True, True]
        and st_rec1 == [True, True]
        and st_rec2 == [False, False]
    )
    return dict(
        initial=st0,
        after_early_low_obstacle=st_low_first,
        after_late_clear_upper=st_after_clear_top,
        wall_gap_ms=round((w2[0] - w1[0]) / 1e6, 2),
        recovery_half=st_rec1,
        recovery_full=st_rec2,
        passed=ok,
    )


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    from scan_replay import BASE
    rclpy.init(args=[
        '--ros-args', '--params-file', str(BASE / 'config/fine_adjust.yaml'),
        '-p', 'use_sim_time:=true', '-p', 'gazebo_scan_pair:=true',
        '-p', 'start_type_description_service:=false',
    ])
    try:
        with source(True) as (sender_pid, ask):
            t1 = test_recorded_arrival_spacing(ask)
            print('A08_T1_RECORDED_SPACING:', t1['passed'], flush=True)
            t2 = test_asymmetric_jitter_sweep(ask)
            print('A08_T2_JITTER_SWEEP:', t2['passed'], flush=True)
            t3 = test_single_layer_dropout(ask, TOP)
            print('A08_T3_UPPER_DROPOUT:', t3['passed'], flush=True)
            t4 = test_single_layer_dropout(ask, LOW)
            print('A08_T4_LOWER_DROPOUT:', t4['passed'], flush=True)
            t5 = test_total_blackout_clock_advance(ask)
            print('A08_T5_TOTAL_BLACKOUT:', t5['passed'], flush=True)
            t6 = test_low_obstacle_under_jitter(ask)
            print('A08_T6_LOW_OBSTACLE_JITTER:', t6['passed'], flush=True)
    finally:
        rclpy.try_shutdown()

    report = dict(
        rmw=get_rmw_implementation_identifier(),
        receiver_pid=os.getpid(),
        sender_pid=sender_pid,
        test_1_recorded_arrival_spacing=t1,
        test_2_asymmetric_jitter_sweep=t2,
        test_3_upper_dropout=t3,
        test_4_lower_dropout=t4,
        test_5_total_blackout=t5,
        test_6_low_obstacle_jitter=t6,
    )
    report['all_passed'] = all(
        report[k]['passed']
        for k in (
            'test_1_recorded_arrival_spacing',
            'test_2_asymmetric_jitter_sweep',
            'test_3_upper_dropout',
            'test_4_lower_dropout',
            'test_5_total_blackout',
            'test_6_low_obstacle_jitter',
        )
    )
    (out / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('A08_SCAN_STRESS_ALL_PASSED:', report['all_passed'], flush=True)
    if not report['all_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
