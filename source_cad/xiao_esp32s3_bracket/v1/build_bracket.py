"""XIAO ESP32-S3 snap carrier on the existing ESP32 bracket's PCB holes.

Millimetres. Requires CadQuery, trimesh, VTK, and the official board STEP.
This is a fit prototype, not an experimentally qualified retention design.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cadquery as cq
import trimesh

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
PRINT = ROOT / 'source_cad/print_pack/2026-10-23_xiao'
P = {
    'units': 'mm', 'board_nominal_length_width': [21.0, 17.8],
    'board_pcb_thickness_from_vendor_step': 1.25,
    'carrier_length_width_thickness': [56.0, 36.0, 3.0],
    'mount_hole_pitch': [46.5, 23.5], 'mount_hole_diameter': 3.4,
    'existing_standoff_length': 8.0,
    'board_underside_z': 12.0,
    'header_row_centres_y': [-7.62, 7.62],
    'header_clearance_slot_length_width': [18.4, 5.5],
    'clip_inner_wall_x_abs': 10.8, 'clip_outer_wall_x_abs': 11.9,
    'clip_tip_x_abs': 9.6, 'clip_tip_z': 14.45,
    'clip_max_z': 15.65, 'clip_centres_y': [-7.7, 7.7],
    'clip_width': 1.4,
    'usb_strain_relief_slot_centres_xy': [[18, -8], [18, 8]],
    'usb_strain_relief_slot_size': [3.0, 4.0],
    'board_variant': 'standard, no Sense expansion; headers projecting from PCB back',
    'status': 'first-fit PETG prototype; no physical fit/retention test',
}


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1-x0, y1-y0, z1-z0,
                                 centered=False).translate((x0, y0, z0))


def build(coupon=False):
    width, depth = (28, 26) if coupon else P['carrier_length_width_thickness'][:2]
    part = box(-width/2, width/2, -depth/2, depth/2, 0, 3).edges('|Z').fillet(2)
    # Back of the standard board is bare except pads/solder; support its centre.
    part = part.union(box(-9.4, 9.4, -3, 3, 2.5, P['board_underside_z']))
    for y in P['header_row_centres_y']:
        length, slot_width = P['header_clearance_slot_length_width']
        part = part.cut(box(-length/2, length/2, y-slot_width/2,
                            y+slot_width/2, -1, 13))
    # Four compliant end fingers leave both long header rows and USB unobstructed.
    # The inward lip underside rises at 45 degrees for support-free printing.
    profile = [(10.8, 2.5), (11.9, 2.5), (11.9, P['clip_max_z']),
               (P['clip_tip_x_abs'], P['clip_tip_z']), (10.8, 13.25)]
    for side in (-1, 1):
        for y in P['clip_centres_y']:
            plane = cq.Plane(origin=(0, y+P['clip_width']/2, 0),
                             xDir=(1, 0, 0), normal=(0, -1, 0))
            finger = cq.Workplane(plane).polyline([(side*x, z) for x, z in profile])
            part = part.union(finger.close().extrude(P['clip_width']))
    if not coupon:
        for x in (-23.25, 23.25):
            for y in (-11.75, 11.75):
                part = part.cut(cq.Workplane('XY').center(x, y).circle(1.7).extrude(5))
        for x, y in P['usb_strain_relief_slot_centres_xy']:
            sx, sy = P['usb_strain_relief_slot_size']
            part = part.cut(box(x-sx/2, x+sx/2, y-sy/2, y+sy/2, -1, 4))
    return part.clean().val()


def normalise_board(path):
    board = cq.importers.importStep(str(path)).val().rotate((0, 0, 0), (1, 0, 0), 90)
    pcb = max(board.Solids(), key=lambda s: s.Volume())
    b = pcb.BoundingBox()
    assert abs(b.xlen-21) < .1 and abs(b.ylen-17.8) < .1
    assert abs(b.zlen-P['board_pcb_thickness_from_vendor_step']) < .01
    return board.translate((-(b.xmin+b.xmax)/2, -(b.ymin+b.ymax)/2,
                            P['board_underside_z']-b.zmin))


def check_and_export(name, solid):
    assert solid.isValid() and len(solid.Solids()) == 1, name
    step = OUT / (name + '.step')
    cq.exporters.export(solid, str(step))
    reopened = cq.importers.importStep(str(step)).val()
    assert reopened.isValid() and len(reopened.Solids()) == 1
    assert abs(reopened.Volume()-solid.Volume()) < .001
    stl = PRINT / (name + '_mm.stl')
    solid.exportStl(str(stl), tolerance=.01, angularTolerance=.06, relative=False, ascii=False)
    mesh = trimesh.load_mesh(stl)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0
    assert len(mesh.split()) == 1
    b = solid.BoundingBox()
    dimensions = [b.xlen, b.ylen, b.zlen]
    assert max(abs(a-b) for a, b in zip(mesh.extents, dimensions)) < .02
    return {'part': name, 'dimensions_xyz_mm': dimensions, 'volume_mm3': solid.Volume(),
            'valid_single_solid': True, 'step_roundtrip': True,
            'mesh_watertight_single_component': True,
            'stl_sha256': hashlib.sha256(stl.read_bytes()).hexdigest()}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--board-step', type=Path, required=True)
    args = ap.parse_args()
    PRINT.mkdir(parents=True, exist_ok=True)
    carrier, coupon = build(), build(coupon=True)
    board = normalise_board(args.board_step)
    assert carrier.intersect(board).Volume() < .001
    # Representative 1x7 header / connector envelopes, not manufacturer models.
    headers = [box(-8.89, 8.89, y-1.27, y+1.27, -3, 12).val()
               for y in P['header_row_centres_y']]
    usb = box(12.1, 38.1, -6, 6, 12.3, 22.3).val()
    assert all(carrier.intersect(s).Volume() < .001 for s in headers+[usb])
    # Verify the lips actually capture the PCB at the end of the free Z travel.
    pcb = max(board.Solids(), key=lambda s: s.Volume())
    assert carrier.intersect(pcb.translate((0, 0, 1))).Volume() > .001
    for side in (-1, 1):
        for y in P['clip_centres_y']:
            area = box(min(9*side, 12*side), max(9*side, 12*side),
                       y-1, y+1, 13, 16).val()
            lip = carrier.intersect(area)
            assert lip.intersect(pcb.translate((0, 0, 1))).Volume() > .001
    parts = [check_and_export('xiao_esp32s3_carrier_v1', carrier),
             check_and_export('xiao_esp32s3_fit_coupon_v1', coupon)]
    old_path = ROOT/'source_cad/esp32_bracket/v1/esp32_bracket_v1.step'
    old = cq.importers.importStep(str(old_path)).val()
    # Use the original CAD coordinate system; PCB points out/down from the gripper.
    def installed(s):
        return s.rotate((0, 0, 0), (1, 0, 0), 180).translate((-46.2, 43.494, -87.725))
    assert old.intersect(installed(carrier)).Volume() < .001
    assert all(old.intersect(installed(s)).Volume() < .001 for s in headers+[board, usb])
    # Nominal original PCB-hole/standoff alignment; no claim about as-printed holes.
    holes = [[x, y] for x in (-23.25, 23.25) for y in (-11.75, 11.75)]
    spacers = []
    for x, y in holes:
        spacers.append(cq.Workplane('XY').center(x, y).circle(3).circle(1.7)
                       .extrude(-8).val())
    assembly = cq.Assembly(name='XIAO_CARRIER_FIRST_FIT')
    assembly.add(carrier, name='print_carrier', color=cq.Color(.16, .58, .77))
    assembly.add(board, name='official_board_reference', color=cq.Color(.24, .29, .32))
    for i, s in enumerate(headers):
        assembly.add(s, name=f'header_envelope_{i}', color=cq.Color(.15, .15, .15))
    assembly.save(str(OUT/'xiao_carrier_board_review.step'))
    sys.path.insert(0, str(ROOT/'source_cad/backplate/v2'))
    from render_cad import render
    render([(carrier, (.16,.58,.77))], OUT/'carrier_preview.png',
           (90,-110,100), (0,0,5), 34)
    render([(carrier, (.16,.58,.77)), (board, (.3,.32,.35))]
           + [(s, (.12,.12,.12)) for s in headers], OUT/'board_installed_preview.png',
           (90,-100,90), (0,0,8), 34)
    render([(old, (.68,.71,.74)), (installed(carrier), (.16,.58,.77)),
            (installed(board), (.3,.32,.35))]
           + [(installed(s), (.12,.12,.12)) for s in headers]
           + [(installed(s), (.85,.8,.6)) for s in spacers],
           OUT/'existing_bracket_installation.png', (-170,210,-180), (-44,43,-86), 57)
    report = {'date': '2026-10-23', 'parameters': P, 'parts': parts,
              'official_step_sha256': hashlib.sha256(args.board_step.read_bytes()).hexdigest(),
              'official_model_url': 'https://files.seeedstudio.com/wiki/SeeedStudio-XIAO-ESP32S3/res/seeed-studio-xiao-esp32s3-3d_model.zip',
              'mount_interface_source': str(old_path.relative_to(ROOT)),
              'mount_interface_source_sha256': hashlib.sha256(old_path.read_bytes()).hexdigest(),
              'checks': {'official_board_no_overlap': True,
                         'representative_headers_and_usb_no_overlap': True,
                         'pcb_captured_after_1mm_lift': True,
                         'all_four_lips_capture_pcb': True,
                         'old_bracket_no_overlap': True},
              'limits': ['CAD nominal geometry only; no physical fit or retention evidence.',
                         'Socket bodies, solder, actual PCB revision and USB cable require measurement.',
                         'PETG clip flex, print shrinkage, fatigue and thermal creep unqualified.',
                         'Header/USB proxy shapes are assumed envelopes; not measured parts.',
                         'Existing clamp, whole gripper, cables and wrist not re-qualified.']}
    (OUT/'parameters_and_checks.json').write_text(json.dumps(report, indent=2)+'\n')
    (PRINT/'export_manifest.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({'parts': parts, 'checks': report['checks']}, indent=2), flush=True)


if __name__ == '__main__':
    main()
