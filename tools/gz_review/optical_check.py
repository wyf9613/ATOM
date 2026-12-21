"""Read-only score for 156d28b G1 RGB, unperturbed four-slot scene, ID 1.
No ROS interfaces. The nominal scene point must never feed a controller.
"""
import json
import math
import numpy as np

# camera_experiment.py: G1 mount metres, optical x/y/z = -Y/+X/+Z in EEF.
OFFSET = np.array([-.080, 0., .060])
FOCAL = 320 / math.tan(1.0472 / 2)
NOMINAL = np.array([.49487157377808344, .6306008051583846, .167])


def project(position, rotation, target):
    camera = position + rotation @ OFFSET
    down, right, forward = rotation[:, 0], -rotation[:, 1], rotation[:, 2]
    delta = target - camera
    depth = float(delta @ forward)
    horizontal = np.linalg.norm(forward[:2])
    if depth <= .080 or horizontal < 1e-8:
        raise ValueError('Outside the G1 frontal projection model')
    along = np.r_[forward[:2] / horizontal, 0.]
    side = np.array([-along[1], along[0], 0.])
    scale = FOCAL / depth
    uv = scale * np.array([delta @ right, delta @ down])
    # Exact decomposition in the observed pose, with the same projective
    # denominator. At zero elevation down.along vanishes. No pose edits.
    pitch = scale * (delta @ along) * (down @ along)
    height = scale * delta[2] * down[2]
    cross = scale * (delta @ side) * (down @ side)
    assert abs(pitch + height + cross - uv[1]) < 1e-7
    return dict(predicted_px=uv.tolist(), pitch_v_px=pitch, height_v_px=height,
                lateral_v_px=cross, depth_mm=1000 * depth,
                tag_minus_camera_z_mm=1000 * delta[2],
                tag_above_ray_mm=1000 * (delta[2] - (delta @ along) * forward[2] / horizontal),
                elevation_deg=math.degrees(math.atan2(forward[2], horizontal)))


def score(root, pre, audit, stamps, position, rotation):
    assert pre['camera_mode']=='rgb' and pre['robot_frame']=='link_base'
    assert pre['rack_tag_ids']==[0,1,2,3] and pre['target_tag_id']==1
    tag = pre['expected_tag_poses_robot']['1']['position_m']
    target = np.array([tag[k] for k in 'xyz'])
    if not np.allclose(target, NOMINAL, rtol=0, atol=1e-8):
        raise ValueError('Not the nominal four-slot scene')
    if audit.get('segments'):
        report = json.loads((root/'approach_report.json').read_text())
        for name, section in report['segments'].items():
            end = (np.searchsorted(stamps,audit['segments']['perpendicular']['lock_ns'])-1
                   if name=='alignment' else -1)
            geo = section['final_geometry']
            # Check actual FK vs controller-reported extrinsics at segment end.
            # A large timing or extrinsics discrepancy should stop attribution.
            if (np.linalg.norm(position[end]+rotation[end]@OFFSET-geo['camera']) > .001
                    or np.linalg.norm(rotation[end,:,2]-geo['optical']) > .001):
                raise ValueError('Endpoint mismatch: check camera, FK and timing')
    images = json.loads((root/'pixels.json').read_text())
    first = audit['segments']['alignment']['lock_ns'] if audit.get('segments') else audit['pre_ns']
    selected = {'first':first, 'last':audit['last_image_ns']}
    if audit.get('segments'):
        selected['lock'] = audit['segments']['perpendicular']['lock_ns']
    records = {}
    counts = dict(images=0, no_detection=0, joint_skew_over_5ms=0)
    for k, image in sorted(images.items(),key=lambda item:int(item[0])):
        t = int(k)
        if not first <= t <= audit['last_image_ns']:
            continue
        counts['images'] += 1
        if 'delta_px' not in image:
            counts['no_detection'] += 1
            continue
        j = int(np.searchsorted(stamps,t))
        i = min([max(0,j-1), min(len(stamps)-1,j)],key=lambda i:abs(stamps[i]-t))
        if abs(stamps[i]-t)>5000000:
            counts['joint_skew_over_5ms'] += 1
            continue
        row = project(position[i],rotation[i],target)
        error = np.linalg.norm(np.array(image['delta_px'])-row['predicted_px'])
        row.update(observed_px=image['delta_px'], error_px=error,
                   joint_minus_image_ms=(stamps[i]-t)/1e6)
        records[k]=row
    errors = [v['error_px'] for v in records.values()]
    if not errors:
        raise ValueError('No synchronized detections')
    summary = dict(**counts, paired=len(errors), median_error_px=float(np.median(errors)),
                   p95_error_px=float(np.percentile(errors,95)), max_error_px=float(max(errors)),
                   keyframes={name:records.get(str(t)) for name,t in selected.items()})
    (root/'optical.json').write_text(json.dumps(dict(summary=summary, frames=records),
                                               indent=2, allow_nan=False))
    print('G1 projection pairs',len(errors),'median residual (px)',summary['median_error_px'])
