"""Run probe_narrowphase across all 60 deduplicated A03 SDFs and compare with Gazebo archive."""
from collections import defaultdict
import json
import math
from pathlib import Path
import subprocess

CASES_JSON = Path('/candidates/cases.json')
POINTS_JSON = Path('/contact_frame/points.json')
INVARIANCE_DIR = Path('/invariance')
PROBE_BIN = Path('/tmp/a03_build/probe_narrowphase')
OUT = Path('/results')


def load_gazebo_truth():
    rows = json.loads(POINTS_JSON.read_text())
    truth = {}
    for r in rows:
        if r['engine'] != 'bullet-featherstone':
            continue
        key = f"{r['case']}_{r['mode']}"
        by_tip = {}
        for p in r['points']:
            by_tip[p['tip']] = dict(depth_mm=p['depth_mm'], normal_deg=p['normal_deg'])
        truth[key] = by_tip
    return truth


def find_sdfs(case_names):
    found = {}
    for p in sorted(INVARIANCE_DIR.rglob('*.sdf')):
        if p.stem in case_names and p.stem not in found:
            found[p.stem] = p
    assert len(found) == len(case_names), f'{len(found)} != {len(case_names)}'
    return found


def main():
    cases = json.loads(CASES_JSON.read_text())
    truth = load_gazebo_truth()
    sdfs = find_sdfs(set(cases.keys()))

    stats = defaultdict(lambda: dict(
        overlap_left_pos=0, overlap_right_pos=0, overlap_both_pos=0,
        overlap_left_kept=0, overlap_right_kept=0,
        overlap_bad_normal=0, max_depth_err_mm=0.0,
        sep_false_pos=0, sep_kept=0,
        degenerate_hits=0,
    ))
    exact_match_gazebo = dict(
        total_tip_checks=0,
        kept_matches=0,
        pos_matches=0,
        max_depth_diff_mm=0.0,
        max_normal_diff_deg=0.0,
        mismatches=[],
    )
    per_case = {}

    for name in sorted(cases.keys()):
        meta = cases[name]
        nom = float(meta['nominal_overlap_mm'])
        overlap = nom > 0.0
        proc = subprocess.run([str(PROBE_BIN), str(sdfs[name])], check=True,
                              capture_output=True, text=True)
        case_probes = defaultdict(dict)
        for line in proc.stdout.splitlines():
            cols = line.split('\t')
            probe, tip = cols[0], cols[1]
            has_pt = bool(int(cols[2]))
            kept = bool(int(cols[3]))
            depth_mm = float(cols[4]) if cols[4] != 'nan' else None
            cbt_mm = float(cols[5])
            norm_deg = float(cols[6]) if cols[6] != 'nan' else None
            normal = [float(cols[7]), float(cols[8]), float(cols[9])]
            method, iters, degen, nverts = int(cols[10]), int(cols[11]), int(cols[12]), int(cols[13])
            m_box, m_cyl = float(cols[14]), float(cols[15])
            case_probes[probe][tip] = dict(
                has_point=has_pt, kept=kept, depth_mm=depth_mm, cbt_mm=cbt_mm,
                normal_deg=norm_deg, normal_world=normal,
                last_used_method=method, cur_iter=iters,
                degenerate_simplex=degen, num_verts=nverts,
                box_margin_mm=m_box, cyl_margin_mm=m_cyl,
            )

        per_case[name] = dict(nominal_overlap_mm=nom, diameter_mm=meta['diameter_mm'],
                              probes=dict(case_probes))

        # Cross-check bullet_default against actual Gazebo Physics 7 Bullet Featherstone archive
        gz = truth[name]
        for tip in ('left_3', 'right_3'):
            exact_match_gazebo['total_tip_checks'] += 1
            rec = case_probes['bullet_default'][tip]
            gz_rec = gz.get(tip)
            gz_kept = gz_rec is not None
            gz_pos = gz_kept and gz_rec['depth_mm'] > 0.0
            pr_pos = rec['kept'] and (rec['depth_mm'] is not None) and (rec['depth_mm'] > 0.0)
            if rec['kept'] == gz_kept:
                exact_match_gazebo['kept_matches'] += 1
            else:
                exact_match_gazebo['mismatches'].append(dict(case=name, tip=tip, probe=rec, gazebo=gz_rec))
            if pr_pos == gz_pos:
                exact_match_gazebo['pos_matches'] += 1
            if rec['kept'] and gz_kept:
                dd = abs(rec['depth_mm'] - gz_rec['depth_mm'])
                dn = abs(rec['normal_deg'] - gz_rec['normal_deg'])
                exact_match_gazebo['max_depth_diff_mm'] = max(exact_match_gazebo['max_depth_diff_mm'], dd)
                exact_match_gazebo['max_normal_diff_deg'] = max(exact_match_gazebo['max_normal_diff_deg'], dn)

        for probe, tips in case_probes.items():
            st = stats[probe]
            l, r = tips['left_3'], tips['right_3']
            l_pos = l['kept'] and l['depth_mm'] is not None and l['depth_mm'] > 0.0
            r_pos = r['kept'] and r['depth_mm'] is not None and r['depth_mm'] > 0.0
            if overlap:
                if l['kept']:
                    st['overlap_left_kept'] += 1
                if r['kept']:
                    st['overlap_right_kept'] += 1
                if l_pos:
                    st['overlap_left_pos'] += 1
                if r_pos:
                    st['overlap_right_pos'] += 1
                if l_pos and r_pos:
                    st['overlap_both_pos'] += 1
                for side in (l, r):
                    if side['degenerate_simplex'] != 0:
                        st['degenerate_hits'] += 1
                    if side['kept'] and side['normal_deg'] is not None and side['normal_deg'] > 5.0:
                        st['overlap_bad_normal'] += 1
                    if side['kept'] and side['depth_mm'] is not None:
                        st['max_depth_err_mm'] = max(st['max_depth_err_mm'], abs(side['depth_mm'] - nom))
            else:
                if l['kept'] or r['kept']:
                    st['sep_kept'] += 1
                if l_pos or r_pos:
                    st['sep_false_pos'] += 1

    summary = dict(
        cases_total=len(cases),
        overlap_cases=sum(1 for v in cases.values() if float(v['nominal_overlap_mm']) > 0),
        separated_cases=sum(1 for v in cases.values() if float(v['nominal_overlap_mm']) <= 0),
        exact_match_vs_gazebo_bullet_featherstone=exact_match_gazebo,
        probes={k: {sk: round(sv, 6) if isinstance(sv, float) else sv for sk, sv in v.items()}
                for k, v in stats.items()},
    )
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    (OUT / 'cases.json').write_text(json.dumps(per_case, indent=2, allow_nan=False) + '\n')
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == '__main__':
    main()
