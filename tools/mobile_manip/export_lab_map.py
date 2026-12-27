#!/usr/bin/env python3
"""Export static 2D occupancy grid (.pgm + .yaml) from lab_world.py for AMCL & Nav2.

Intentionally EXCLUDES the temporary 21.5 cm low chemical spill containment tray so it
remains an unmapped dynamic obstacle discovered online by Nav2's local_costmap via /scan_low!
"""
import argparse
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lab_world  # noqa: E402

RESOLUTION = 0.05
X_MIN, X_MAX = -2.80, 3.80
Y_MIN, Y_MAX = -2.75, 3.45


def collect_static_footprints():
    """Extract all static collision boxes and cylinders intersecting z in [0.02, 1.60] m."""
    models = (
        lab_world.build_lab_room(),
        lab_world.build_station_a_opentrons(),
        lab_world.build_station_b_dynapro(),
        lab_world.build_central_island(),
        lab_world.build_fume_hood_and_cabinets(),
    )
    boxes = []
    cyls = []
    for m in models:
        for col in m.findall('.//collision'):
            pose_vals = [float(v) for v in col.findtext('pose', '0 0 0 0 0 0').split()]
            cx, cy, cz = pose_vals[:3]
            b = col.find('geometry/box/size')
            if b is not None:
                sx, sy, sz = [float(v) for v in b.text.split()]
                if cz + sz * 0.5 >= 0.02 and cz - sz * 0.5 <= 1.60:
                    boxes.append((cx - sx * 0.5, cx + sx * 0.5, cy - sy * 0.5, cy + sy * 0.5))
            c = col.find('geometry/cylinder')
            if c is not None:
                r = float(c.findtext('radius'))
                length = float(c.findtext('length'))
                if cz + length * 0.5 >= 0.02 and cz - length * 0.5 <= 1.60:
                    cyls.append((cx, cy, r))
    return boxes, cyls


def export_map(out_dir: Path, stem: str = 'chem_lab_20261225'):
    out_dir.mkdir(parents=True, exist_ok=True)
    width = int(round((X_MAX - X_MIN) / RESOLUTION))
    height = int(round((Y_MAX - Y_MIN) / RESOLUTION))
    boxes, cyls = collect_static_footprints()

    # Inside room perimeter is free (254), outside room perimeter is unknown (205), obstacles are occupied (0)
    data = bytearray(width * height)
    for row in range(height):
        # PGM row 0 is Y_MAX - 0.5*res
        y = Y_MIN + (height - row - 0.5) * RESOLUTION
        for col in range(width):
            x = X_MIN + (col + 0.5) * RESOLUTION
            in_room = (-2.42 <= x <= 3.42) and (-2.39 <= y <= 3.08)
            occ = False
            for x0, x1, y0, y1 in boxes:
                if x0 <= x <= x1 and y0 <= y <= y1:
                    occ = True
                    break
            if not occ:
                for cx, cy, r in cyls:
                    if math.hypot(x - cx, y - cy) <= r:
                        occ = True
                        break
            if occ:
                val = 0
            elif in_room:
                val = 254
            else:
                val = 205
            data[row * width + col] = val

    pgm_path = out_dir / f'{stem}.pgm'
    yaml_path = out_dir / f'{stem}.yaml'
    header = f'P5\n{width} {height}\n255\n'.encode('ascii')
    pgm_path.write_bytes(header + bytes(data))
    yaml_path.write_text(
        f'# Static Chemistry Automation Lab map exported from lab_world.py (excludes temporary low spill tray)\n'
        f'image: {stem}.pgm\n'
        f'mode: trinary\n'
        f'resolution: {RESOLUTION}\n'
        f'origin: [{X_MIN}, {Y_MIN}, 0.0]\n'
        f'negate: 0\n'
        f'occupied_thresh: 0.65\n'
        f'free_thresh: 0.25\n'
    )
    return pgm_path, yaml_path, width, height


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out-dir', type=Path,
                   default=Path('/Users/wuyifan/Desktop/学习/研究生/capstone/ATOM/ros2_ws/src/atom_mobile_manip/maps'))
    p.add_argument('--stem', default='chem_lab_20261225')
    args = p.parse_args()
    pgm, yml, w, h = export_map(args.out_dir, args.stem)
    print(f'Exported {pgm} ({w}x{h} @ {RESOLUTION} m) and {yml}')


if __name__ == '__main__':
    main()
