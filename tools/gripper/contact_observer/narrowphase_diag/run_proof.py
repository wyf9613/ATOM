"""Run prove_voronoi across all 60 A03 SDFs to isolate the two hardcoded Bullet 3.24 constants."""
from collections import defaultdict
import json
from pathlib import Path
import subprocess

CASES_JSON = Path('/candidates/cases.json')
INVARIANCE_DIR = Path('/invariance')
BIN = Path('/tmp/a03_build/prove_voronoi')
OUT = Path('/results')


def main():
    cases = json.loads(CASES_JSON.read_text())
    sdfs = {}
    for p in sorted(INVARIANCE_DIR.rglob('*.sdf')):
        if p.stem in cases and p.stem not in sdfs:
            sdfs[p.stem] = p
    assert len(sdfs) == len(cases)

    stats = defaultdict(lambda: dict(
        large_both_pos=0, small_both_pos=0,
        overlap_left_pos=0, overlap_right_pos=0, overlap_both_pos=0,
        overlap_bad_normal=0, max_depth_err_mm=0.0,
        sep_false_pos=0, tet_degen_events=0, in_simplex_events=0,
        min_signd_seen=1e9, max_signd_degen=0.0,
    ))
    examples = {}

    for name in sorted(cases.keys()):
        meta = cases[name]
        nom = float(meta['nominal_overlap_mm'])
        diam = int(meta['diameter_mm'])
        overlap = nom > 0.0
        proc = subprocess.run([str(BIN), str(sdfs[name])], check=True,
                              capture_output=True, text=True)
        by_label = defaultdict(dict)
        for line in proc.stdout.splitlines():
            c = line.split('\t')
            by_label[c[0]][c[1]] = dict(
                valid=bool(int(c[2])), kept=bool(int(c[3])),
                depth_mm=float(c[4]) if c[4] != 'nan' else None,
                normal_deg=float(c[5]) if c[5] != 'nan' else None,
                iter=int(c[6]), degen=int(c[7]),
                in_simplex_hits=int(c[8]), tet_degen_hits=int(c[9]),
                min_signd=float(c[10]),
            )
        if name in ('large_deep_0_base', 'large_deep_0_pivot90', 'large_deep_0_pivot180',
                    'small_deep_0_base', 'small_after_0_base'):
            examples[name] = dict(by_label)

        for label, tips in by_label.items():
            st = stats[label]
            l, r = tips['left_3'], tips['right_3']
            lp = l['kept'] and l['depth_mm'] is not None and l['depth_mm'] > 0
            rp = r['kept'] and r['depth_mm'] is not None and r['depth_mm'] > 0
            if overlap:
                if lp:
                    st['overlap_left_pos'] += 1
                if rp:
                    st['overlap_right_pos'] += 1
                if lp and rp:
                    st['overlap_both_pos'] += 1
                    if diam == 25:
                        st['large_both_pos'] += 1
                    else:
                        st['small_both_pos'] += 1
                for side in (l, r):
                    st['tet_degen_events'] += side['tet_degen_hits']
                    st['in_simplex_events'] += side['in_simplex_hits']
                    if side['min_signd'] >= 0:
                        st['min_signd_seen'] = min(st['min_signd_seen'], side['min_signd'])
                        if side['tet_degen_hits'] > 0:
                            st['max_signd_degen'] = max(st['max_signd_degen'], side['min_signd'])
                    if side['kept'] and side['normal_deg'] is not None and side['normal_deg'] > 5.0:
                        st['overlap_bad_normal'] += 1
                    if side['kept'] and side['depth_mm'] is not None:
                        st['max_depth_err_mm'] = max(st['max_depth_err_mm'], abs(side['depth_mm'] - nom))
            else:
                if lp or rp:
                    st['sep_false_pos'] += 1

    out = dict(
        thresholds_summary={k: {sk: round(sv, 8) if isinstance(sv, float) else sv for sk, sv in v.items()}
                            for k, v in stats.items()},
        examples=examples,
    )
    (OUT / 'voronoi_proof.json').write_text(json.dumps(out, indent=2, allow_nan=False) + '\n')
    print(json.dumps(out['thresholds_summary'], indent=2), flush=True)


if __name__ == '__main__':
    main()
