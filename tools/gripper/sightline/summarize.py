"""Verify and summarize the 18 static sightline captures in output/sightline_20261224."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
import layout  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
ARCHIVE = REPO / 'output' / 'sightline_20261224'


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_and_summarize(folder: Path = ARCHIVE) -> dict:
    assert (folder / 'frames_audit.json').is_file()
    rows = []
    loaded = {}
    for name in sorted(layout.KEYS):
        rec_path = folder / f'{name}.json'
        assert rec_path.is_file(), f'missing {rec_path}'
        rec = json.loads(rec_path.read_text())
        assert rec['name'] == name
        assert sha256(folder / f'{name}.sdf') == rec['scene_sha256']
        assert sha256(folder / f'{name}.timing.json') == rec['timing_sha256']
        log_path = folder / f'{name}.log'
        assert log_path.is_file() and log_path.stat().st_size == 0
        for view in layout.VIEWS:
            pic = rec['pictures'][view]
            pic_path = folder / pic['file']
            assert sha256(pic_path) == pic['sha256'], f'sha mismatch {pic_path}'
        loaded[name] = rec

    for rack in ('four', 'small', 'large'):
        for stage in layout.STAGES:
            seat_name = f'{rack}_{stage}_seat'
            seat = loaded[seat_name]
            seat_img = np.array(Image.open(folder / f'{seat_name}.rgb.png').convert('L'))
            tgt = seat['plan']['target']
            anchor = seat['plan']['anchor']
            for pos in layout.POSITIONS:
                name = f'{rack}_{stage}_{pos}'
                rec = loaded[name]
                img = np.array(Image.open(folder / f'{name}.rgb.png').convert('L'))
                diff = np.abs(img.astype(int) - seat_img.astype(int))
                tag_hits = {}
                target_roi = None
                for obs in rec['observations']:
                    xs = [c[0] for c in obs['quad']]
                    ys = [c[1] for c in obs['quad']]
                    x0, x1 = max(0, int(min(xs))), min(800, int(max(xs)) + 1)
                    y0, y1 = max(0, int(min(ys))), min(600, int(max(ys)) + 1)
                    roi_diff = diff[y0:y1, x0:x1]
                    n_diff = int((roi_diff > 0).sum())
                    area = int(roi_diff.size)
                    roi_img = img[y0:y1, x0:x1]
                    entry = {
                        'diff_px': n_diff,
                        'area_px': area,
                        'pct': round(100.0 * n_diff / area, 2),
                        'gray_min': int(roi_img.min()),
                        'gray_max': int(roi_img.max()),
                    }
                    if n_diff > 0:
                        tag_hits[str(obs['id'])] = entry
                    if obs['id'] == tgt:
                        target_roi = entry
                assert target_roi is not None, f'target {tgt} missing in {name}'
                rows.append({
                    'name': name,
                    'rack': rack,
                    'stage': stage,
                    'placement': pos,
                    'anchor': anchor,
                    'target': tgt,
                    'above_mm': rec['plan']['above_mm'],
                    'tube_from_lens_mm': [round(v, 3) for v in rec['plan']['tube_from_lens_mm']],
                    'visible_ids': [o['id'] for o in rec['observations']],
                    'target_detected': tgt in [o['id'] for o in rec['observations']],
                    'observations_equal_seat': rec['observations'] == seat['observations'],
                    'rgb_sha256': rec['pictures']['rgb']['sha256'],
                    'full_diff_px_vs_seat': int((diff > 0).sum()),
                    'max_diff_vs_seat': int(diff.max()),
                    'target_roi_vs_seat': target_roi,
                    'tag_roi_hits_vs_seat': tag_hits,
                    'timing_ns': rec['selection']['ns'],
                })

    summary = {
        'source_tmp': 'tmp/sightline_1jXlEfZe',
        'cases': len(rows),
        'all_target_detected': all(r['target_detected'] for r in rows),
        'all_observations_equal_seat': all(r['observations_equal_seat'] for r in rows),
        'small_jaw_equals_axis_rgb': {
            stage: loaded[f'small_{stage}_jaw']['pictures']['rgb']['sha256']
            == loaded[f'small_{stage}_axis']['pictures']['rgb']['sha256']
            for stage in layout.STAGES
        },
        'four_tube_transparency': 0.72,
        'rows': rows,
    }
    return summary


if __name__ == '__main__':
    if len(sys.argv) == 2 and sys.argv[1] == 'write':
        s = verify_and_summarize(ARCHIVE)
        out = ARCHIVE / 'summary.json'
        out.write_text(json.dumps(s, indent=2, allow_nan=False) + '\n')
        print(f'Wrote {out} ({s["cases"]} cases)')
    elif len(sys.argv) == 2 and sys.argv[1] == 'verify':
        s = verify_and_summarize(ARCHIVE)
        expected = json.loads((ARCHIVE / 'summary.json').read_text())
        assert s == expected, 'summary.json mismatch'
        print(f'Verified {ARCHIVE} ({s["cases"]} cases)')
    else:
        raise SystemExit('Usage: summarize.py write|verify')
