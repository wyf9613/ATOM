"""Controlled single-session A06 environment-vs-code isolation diagnostic (v2).

Runs 7 static arms on station_02.sdf (small rack Tag 2, 240 mm, 1100 steps,
1 ms physics step, Bullet Featherstone, -z 1000) in isolated subprocesses so
GZ_PARTITION matches between the Python subscriber and gz sim:
  A_physics_only          : no cameras / no rendering (pure physics + joints)
  B_wrist_1cam_noshadow   : only sim_rgb 800x600, cast_shadows=false
  C_wrist_1cam_shadow     : only sim_rgb 800x600, cast_shadows=true
  D_3cam_noshadow         : original 3 always_on cameras, cast_shadows=false
  E1_3cam_shadow_baseline : unmodified station_02.sdf (3 cameras + shadows)
  E2_3cam_shadow_repeat   : immediate repeat of E1 to detect in-session drift
  F_3cam_render_events    : E1 + ATOM_RENDER_EVENTS=1 (isolates PreRender/PostRender hook)

No production files, models, controllers, or 150 ms thresholds are modified.
"""
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
from statistics import median
import subprocess
import sys
import tempfile
from time import monotonic_ns
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from atom_xarm_sim.perception.markers import detect_rack
from gazebo_bench import Image, Node, stamp
from clocks import Watch

OUT = Path('/results')
ARCHIVE = Path('/station')
MS = 1_000_000
FIRST = 300 * MS
LAST = 900 * MS
RACK_IDS = tuple(range(5))
TARGET_TAG = 2


def reference_rgb(config):
    p = ARCHIVE / config['pictures']['rgb']['file']
    raw = cv2.imread(str(p))
    assert raw is not None
    assert sha256(p.read_bytes()).hexdigest() == config['pictures']['rgb']['sha256']
    return cv2.cvtColor(raw, cv2.COLOR_BGR2RGB)


def detect_once(rgb, K, dictionary):
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    quads, tags = detect_rack(gray, dictionary, RACK_IDS, False, reject_ambiguous=True)
    hits = [q for q, label in zip(quads, tags) if label == TARGET_TAG]
    if len(hits) != 1:
        return None
    quad, = hits
    corners = cv2.cornerSubPix(gray, quad.copy(), (3, 3), (-1, -1), (3, 30, 0.01))
    _, translation, _ = cv2.aruco.estimatePoseSingleMarkers([corners], 40, K, np.zeros(5))
    optical = translation.reshape(3)
    if not np.all(np.isfinite(optical)) or optical[2] <= 0:
        return None
    return dict(tag=TARGET_TAG, optical_mm=optical.tolist(), quad=quad.reshape(4, 2).tolist())


def bench_opencv_standalone(rgb, K):
    dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
    out = {}
    for threads in (1, 4):
        cv2.setNumThreads(threads)
        ref = detect_once(rgb, K, dictionary)
        assert ref is not None
        times = []
        for _ in range(20):
            t0 = monotonic_ns()
            res = detect_once(rgb, K, dictionary)
            t1 = monotonic_ns()
            assert res == ref
            times.append((t1 - t0) / MS)
        out[str(threads)] = dict(
            n=len(times),
            median_ms=round(median(times), 3),
            min_ms=round(min(times), 3),
            max_ms=round(max(times), 3),
        )
    return out


def make_sdf(src_path: Path, dest_path: Path, mode: str):
    tree = ET.parse(src_path)
    world = tree.find('world')
    if mode == 'A_physics_only':
        for plugin in list(world.findall('plugin')):
            if 'sensors' in (plugin.get('filename') or '') or 'Sensors' in (plugin.get('name') or ''):
                world.remove(plugin)
        for model in list(world.findall('model')):
            if model.get('name') in ('side', 'overview'):
                world.remove(model)
            else:
                for link in model.findall('link'):
                    for sensor in list(link.findall('sensor')):
                        if sensor.get('type') == 'camera':
                            link.remove(sensor)
    else:
        if mode in ('B_wrist_1cam_noshadow', 'C_wrist_1cam_shadow'):
            for model in list(world.findall('model')):
                if model.get('name') in ('side', 'overview'):
                    world.remove(model)
        if mode in ('B_wrist_1cam_noshadow', 'D_3cam_noshadow'):
            for light in world.findall('light'):
                cs = light.find('cast_shadows')
                if cs is not None:
                    cs.text = 'false'
    ET.SubElement(world, 'plugin', filename='/tmp/build/librender_clock.so', name='atom::RenderClock')
    tree.write(dest_path)
    cameras = []
    for s in world.findall('.//sensor'):
        if s.get('type') == 'camera':
            cameras.append(dict(
                name=s.get('name'),
                topic=s.findtext('topic'),
                always_on=s.findtext('always_on'),
                width=int(s.findtext('.//width')),
                height=int(s.findtext('.//height')),
            ))
    shadows = [l.findtext('cast_shadows') for l in world.findall('light')]
    return dict(cameras=cameras, total_pixels=sum(c['width'] * c['height'] for c in cameras),
                cast_shadows=shadows)


def parse_clock(path: Path):
    steps = {}
    images = {}
    renders = []
    before_ts = None
    for line in path.read_text().splitlines():
        parts = line.split('\t')
        if len(parts) != 3:
            continue
        ev, sim_s, wall_s = parts[0], int(parts[1]), int(parts[2])
        if ev == 'step':
            steps[sim_s] = wall_s
        elif ev == 'image':
            images[sim_s] = wall_s
        elif ev == 'before':
            before_ts = wall_s
        elif ev == 'after' and before_ts is not None:
            renders.append((before_ts, wall_s, (wall_s - before_ts) / MS))
            before_ts = None
    return steps, images, renders


def parse_observers(path: Path):
    if not path.is_file():
        return {}
    res = {}
    for line in path.read_text().splitlines():
        parts = line.split('\t')
        if len(parts) >= 6:
            res[parts[0]] = dict(reason=parts[1], source=parts[2], tripped=int(parts[3]),
                                 image=int(parts[4]), rejected=int(parts[5]))
    return res


def parse_live_joints(path: Path):
    if not path.is_file():
        return []
    joints = []
    for line in path.read_text().splitlines():
        parts = line.split('\t')
        if len(parts) == 3 and parts[0] == 'j':
            joints.append((int(parts[2]), int(parts[1])))  # (wall_ns, sim_ns)
    return joints


def sim_at_wall(joints, wall_ns):
    # Latest joint sim stamp received at or before wall_ns
    latest = 0
    for jw, js in joints:
        if jw <= wall_ns:
            latest = js
        else:
            break
    return latest


def parse_guest_gap(path: Path):
    if not path.is_file():
        return None
    ts = [int(line.split('\t')[0]) for line in path.read_text().splitlines() if line.strip()]
    if len(ts) < 2:
        return None
    return round(max(b - a for a, b in zip(ts, ts[1:])) / MS, 3)


def parse_rail(path: Path):
    if not path.is_file():
        return 0, 0.0
    max_abs = 0.0
    n = 0
    for line in path.read_text().splitlines():
        parts = line.split()
        if len(parts) >= 4:
            n += 1
            for v in parts[1:4]:
                max_abs = max(max_abs, abs(float(v)))
    return n, max_abs


def run_single_arm(mode: str):
    config = json.loads((ARCHIVE / 'station_02.json').read_text())
    ref_rgb = reference_rgb(config)
    K = np.array(config['K'])
    src_sdf = ARCHIVE / 'station_02.sdf'
    arm_dir = OUT / mode
    if arm_dir.exists():
        shutil.rmtree(arm_dir)
    arm_dir.mkdir(parents=True)
    sdf_path = arm_dir / 'scene.sdf'
    scene_info = make_sdf(src_sdf, sdf_path, mode)

    has_cam = mode != 'A_physics_only'
    use_render_events = mode == 'F_3cam_render_events'
    cv_threads = 4
    cv2.setNumThreads(cv_threads)
    dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
    tags = []
    errors = []

    node = None
    if has_cam:
        node = Node()

        def on_img(msg):
            entered = monotonic_ns()
            try:
                t = stamp(msg)
                if not FIRST <= t <= LAST:
                    return
                arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
                res = detect_once(arr, K, dictionary)
                done = monotonic_ns()
                tags.append(dict(
                    stamp=t,
                    entered=entered,
                    done=done,
                    detect_ms=round((done - entered) / MS, 3),
                    detected=res is not None,
                    sha=sha256(msg.data).hexdigest(),
                ))
            except Exception as exc:
                errors.append(str(exc))

        assert node.subscribe(Image, '/bench/rgb', on_img)

    args = ['gz', 'sim', '-r', '-s']
    if has_cam:
        args.append('--headless-rendering')
    args += ['--iterations', '1100', '--physics-engine',
             'gz-physics-bullet-featherstone-plugin', '-z', '1000', str(sdf_path)]

    env = dict(os.environ)
    env['ATOM_NATIVE_RAIL'] = '1'
    env['ATOM_CLOCK_PAIR'] = '1'
    env['ATOM_RENDER_CLOCK'] = '1'
    if has_cam:
        env['ATOM_OBSERVER_WAIT'] = '1'
        if use_render_events:
            env['ATOM_RENDER_EVENTS'] = '1'
        else:
            env.pop('ATOM_RENDER_EVENTS', None)
    else:
        env['ATOM_NO_RGB_OBSERVER'] = '1'
        env['ATOM_OBSERVER_WAIT'] = '0'
        env.pop('ATOM_RENDER_EVENTS', None)

    with tempfile.TemporaryDirectory(dir='/tmp') as tmp:
        p = Path(tmp)
        t_start = monotonic_ns()
        with Watch(p / 'guest.tsv'), (p / 'gazebo.log').open('w') as log:
            proc = subprocess.run(args, cwd=p, env=env, stdin=subprocess.DEVNULL,
                                  stdout=log, stderr=subprocess.STDOUT, timeout=300)
        t_end = monotonic_ns()
        assert proc.returncode == 0, f'{mode} exited {proc.returncode}'

        steps, images, renders = parse_clock(p / 'clock.tsv')
        observers = parse_observers(p / 'observers.tsv')
        live_joints = parse_live_joints(p / 'live.tsv')
        guest_gap = parse_guest_gap(p / 'guest.tsv')
        rail_n, rail_max = parse_rail(p / 'rail.tsv')

        for fname in ('clock.tsv', 'observers.tsv', 'pacing.tsv', 'gazebo.log', 'guest.tsv'):
            fp = p / fname
            if fp.is_file():
                shutil.copy2(fp, arm_dir / fname)

    wall_total_ms = round((t_end - t_start) / MS, 2)
    sim_window_steps = [t for t in range(FIRST, LAST + 1, 100 * MS)]
    capture_periods = [(steps[b] - steps[a]) / MS for a, b in zip(sim_window_steps, sim_window_steps[1:])]
    step_dts = sorted([(steps[t + MS] - steps[t]) / MS
                       for t in range(FIRST, LAST, MS) if t in steps and (t + MS) in steps])
    sim_span_ms = (steps[LAST] - steps[FIRST]) / MS
    rtf_window = round(600.0 / sim_span_ms, 4)

    win_renders = [r[2] for r in renders if steps[FIRST] <= r[0] <= steps[LAST] + 150 * MS]

    frame_summary = None
    if has_cam:
        by_stamp = {r['stamp']: r for r in tags}
        step_to_native = [(images[s] - steps[s]) / MS for s in sim_window_steps if s in images]
        step_to_py_in = [(by_stamp[s]['entered'] - steps[s]) / MS for s in sim_window_steps if s in by_stamp]
        detect_times = [by_stamp[s]['detect_ms'] for s in sim_window_steps if s in by_stamp]
        prev_to_ready_wall = []
        prev_to_ready_sim = []
        if all(s in images and s in by_stamp for s in sim_window_steps):
            for a, b in zip(sim_window_steps, sim_window_steps[1:]):
                prev_arr = min(images[a], by_stamp[a]['entered'])
                cur_ready = max(images[b], by_stamp[b]['done'])
                prev_to_ready_wall.append((cur_ready - prev_arr) / MS)
                if live_joints:
                    prev_to_ready_sim.append((sim_at_wall(live_joints, cur_ready) - a) / MS)

        ref_sha = sha256(ref_rgb.tobytes()).hexdigest()
        matched_ref = sum(1 for r in tags if r['sha'] == ref_sha)
        frame_summary = dict(
            frames_received=len(tags),
            frames_detected=sum(1 for r in tags if r['detected']),
            frames_matching_ref_rgb=matched_ref,
            errors=errors,
            step_to_native_ms=dict(median=round(median(step_to_native), 2), max=round(max(step_to_native), 2)) if step_to_native else None,
            step_to_py_in_ms=dict(median=round(median(step_to_py_in), 2), max=round(max(step_to_py_in), 2)) if step_to_py_in else None,
            detect_ms=dict(median=round(median(detect_times), 2), max=round(max(detect_times), 2)) if detect_times else None,
            prev_to_ready_wall_ms=dict(
                values=[round(v, 2) for v in prev_to_ready_wall],
                median=round(median(prev_to_ready_wall), 2),
                max=round(max(prev_to_ready_wall), 2),
                pass_150ms=all(v <= 150.0 for v in prev_to_ready_wall),
            ) if prev_to_ready_wall else None,
            prev_to_ready_sim_ms=dict(
                values=[round(v, 2) for v in prev_to_ready_sim],
                median=round(median(prev_to_ready_sim), 2),
                max=round(max(prev_to_ready_sim), 2),
                pass_150ms=all(v <= 150.0 for v in prev_to_ready_sim),
            ) if prev_to_ready_sim else None,
            native_control=observers.get('control'),
        )

    result = dict(
        mode=mode,
        scene=scene_info,
        use_render_events=use_render_events,
        cv_threads=cv_threads,
        wall_total_ms=wall_total_ms,
        window_600ms_wall_ms=round(sim_span_ms, 2),
        window_rtf=rtf_window,
        per_step_ms=dict(
            p50=round(step_dts[len(step_dts) // 2], 3),
            p95=round(step_dts[int(len(step_dts) * 0.95)], 3),
            p99=round(step_dts[int(len(step_dts) * 0.99)], 3),
            max=round(step_dts[-1], 3),
        ),
        capture_period_ms=dict(
            values=[round(v, 2) for v in capture_periods],
            median=round(median(capture_periods), 2),
            min=round(min(capture_periods), 2),
            max=round(max(capture_periods), 2),
            exceeds_150ms=sum(1 for v in capture_periods if v > 150.0),
        ),
        render_passes=dict(
            count=len(win_renders),
            total_all_passes=len(renders),
            median_ms=round(median(win_renders), 2) if win_renders else 0.0,
            max_ms=round(max(win_renders), 2) if win_renders else 0.0,
            sum_window_ms=round(sum(win_renders), 2),
        ),
        rail_samples=rail_n,
        rail_max_abs_mm=rail_max,
        guest_max_clock_gap_ms=guest_gap,
        frames=frame_summary,
    )
    (arm_dir / 'result.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print(json.dumps({
        'mode': mode,
        'px': scene_info['total_pixels'],
        'shadows': scene_info['cast_shadows'][0],
        'rtf': rtf_window,
        'step_p50': result['per_step_ms']['p50'],
        'cap_med': result['capture_period_ms']['median'],
        'cap_max': result['capture_period_ms']['max'],
        'rx': frame_summary['frames_received'] if frame_summary else None,
        'det_med': frame_summary['detect_ms']['median'] if frame_summary and frame_summary['detect_ms'] else None,
        'wall_med': frame_summary['prev_to_ready_wall_ms']['median'] if frame_summary and frame_summary['prev_to_ready_wall_ms'] else None,
        'wall_max': frame_summary['prev_to_ready_wall_ms']['max'] if frame_summary and frame_summary['prev_to_ready_wall_ms'] else None,
        'sim_max': frame_summary['prev_to_ready_sim_ms']['max'] if frame_summary and frame_summary['prev_to_ready_sim_ms'] else None,
        'native_ctrl': frame_summary['native_control']['reason'] if frame_summary and frame_summary['native_control'] else None,
        'guest_gap': guest_gap,
    }), flush=True)


def main():
    if len(sys.argv) == 2:
        run_single_arm(sys.argv[1])
        return
    config = json.loads((ARCHIVE / 'station_02.json').read_text())
    ref_rgb = reference_rgb(config)
    K = np.array(config['K'])
    standalone_cv = bench_opencv_standalone(ref_rgb, K)
    print('standalone_cv:', json.dumps(standalone_cv), flush=True)

    modes = [
        'A_physics_only',
        'B_wrist_1cam_noshadow',
        'C_wrist_1cam_shadow',
        'D_3cam_noshadow',
        'E1_3cam_shadow_baseline',
        'E2_3cam_shadow_repeat',
        'F_3cam_render_events',
    ]
    arms = []
    for mode in modes:
        env = dict(os.environ, GZ_PARTITION=f'a06_v2_{mode}')
        subprocess.run([sys.executable, '-B', __file__, mode], check=True, env=env)
        arms.append(json.loads((OUT / mode / 'result.json').read_text()))

    report = dict(
        station='station_02',
        rack='small',
        target_tag=TARGET_TAG,
        distance_mm=240,
        steps=1100,
        physics_step_ms=1,
        target_hz=1000,
        standalone_opencv_ms=standalone_cv,
        arms=arms,
    )
    (OUT / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Wrote /results/report.json', flush=True)


if __name__ == '__main__':
    main()
