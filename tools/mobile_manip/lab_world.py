"""Complex Chemistry Automation Laboratory Gazebo Harmonic (DART) world builder.

Constructs a realistic 5.8 m x 5.4 m enclosed chemistry & automation laboratory:
  - Epoxy tiled lab floor with painted AGV corridor guide lanes & yellow docking zones
  - East / West / North lab walls (North with glazed observation windows, West with a lab door)
    plus a low South glass curb so the isometric observer camera sees the whole interior
  - Station A (East wall, yaw = 0 deg): Opentrons Flex liquid-handling workstation + small rack
  - Station B (North wall, yaw = +90 deg, orthogonal to A): DynaPro NanoStar DLS analyzer + PC + small rack
  - Central laboratory island (microcentrifuge, laptop, reagent riser, stools)
  - North-East chemical fume hood, West OSHA flammable cabinet, West stainless reagent rack
  - Low-profile chemical spill containment tray (h = 0.215 m):
      strictly ABOVE forward Livox /sim/scan_low (z = 0.18 m) and BELOW /sim/scan (z = 0.25 m),
      so ONLY the lower layer sees it (nominal detour + wide-block safety-hold control).
"""
import math
import xml.etree.ElementTree as ET

from world_builder import BENCH_TOP_Z, build_base_world, build_station_rack

SPAWN_POSE = (0.72, -1.05, 0.0)
STATION_A_POSE = (1.55, -1.05, 0.0)             # East bench, robot faces +X
STATION_B_POSE = (-0.65, 1.25, math.pi / 2.0)   # North bench, robot faces +Y (rotated 90 deg)


def _mat(r, g, b, a=1.0):
    return (
        f'<material><ambient>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</ambient>'
        f'<diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</diffuse>'
        f'<specular>0.12 0.12 0.12 1</specular></material>'
    )


def _box_parts(parts):
    chunks = []
    for idx, (name, pose, size, rgba, collide) in enumerate(parts):
        chunks.append(
            f'<visual name="v_{name}_{idx}"><pose>{pose}</pose>'
            f'<geometry><box><size>{size}</size></box></geometry>{_mat(*rgba)}</visual>'
        )
        if collide:
            chunks.append(
                f'<collision name="c_{name}_{idx}"><pose>{pose}</pose>'
                f'<geometry><box><size>{size}</size></box></geometry></collision>'
            )
    return '\n'.join(chunks)


def _cyl_parts(parts):
    chunks = []
    for idx, (name, pose, radius, length, rgba, collide) in enumerate(parts):
        geo = f'<geometry><cylinder><radius>{radius:.4f}</radius><length>{length:.4f}</length></cylinder></geometry>'
        chunks.append(f'<visual name="vc_{name}_{idx}"><pose>{pose}</pose>{geo}{_mat(*rgba)}</visual>')
        if collide:
            chunks.append(f'<collision name="cc_{name}_{idx}"><pose>{pose}</pose>{geo}</collision>')
    return '\n'.join(chunks)


def _static_model(name, boxes=(), cyls=()):
    return ET.fromstring(f"""
    <model name="{name}">
      <static>true</static>
      <pose>0 0 0 0 0 0</pose>
      <link name="body">
        {_box_parts(boxes)}
        {_cyl_parts(cyls)}
      </link>
    </model>""")


def build_lab_room():
    wall_c = (0.91, 0.92, 0.90, 1.0)
    trim_c = (0.28, 0.31, 0.35, 1.0)
    glass_c = (0.62, 0.80, 0.90, 0.35)
    frame_c = (0.22, 0.24, 0.27, 1.0)
    lane_c = (0.20, 0.62, 0.42, 1.0)
    warn_y = (0.94, 0.76, 0.12, 1.0)
    grid_c = (0.76, 0.79, 0.82, 1.0)

    boxes = [
        ('wall_e', '3.38 0.35 1.30 0 0 0', '0.08 5.46 2.60', wall_c, True),
        ('trim_e', '3.33 0.35 0.06 0 0 0', '0.02 5.40 0.12', trim_c, False),
        ('wall_w', '-2.38 0.35 1.30 0 0 0', '0.08 5.46 2.60', wall_c, True),
        ('trim_w', '-2.33 0.35 0.06 0 0 0', '0.02 5.40 0.12', trim_c, False),
        ('door_panel', '-2.32 -1.55 1.05 0 0 0', '0.04 0.92 2.10', (0.72, 0.75, 0.78, 1.0), False),
        ('door_glass', '-2.30 -1.55 1.48 0 0 0', '0.03 0.42 0.75', glass_c, False),
        ('door_frame_t', '-2.31 -1.55 2.13 0 0 0', '0.06 1.00 0.06', frame_c, False),
        ('wall_n_low', '0.50 3.04 0.60 0 0 0', '5.84 0.08 1.20', wall_c, True),
        ('wall_n_top', '0.50 3.04 2.40 0 0 0', '5.84 0.08 0.40', wall_c, False),
        ('wall_n_l', '-1.92 3.04 1.70 0 0 0', '1.00 0.08 1.00', wall_c, True),
        ('wall_n_mid', '0.55 3.04 1.70 0 0 0', '1.15 0.08 1.00', wall_c, True),
        ('wall_n_r', '2.92 3.04 1.70 0 0 0', '1.00 0.08 1.00', wall_c, True),
        ('win1_glass', '-0.72 3.04 1.70 0 0 0', '1.40 0.03 0.96', glass_c, False),
        ('win2_glass', '1.78 3.04 1.70 0 0 0', '1.30 0.03 0.96', glass_c, False),
        ('win1_mull', '-0.72 3.03 1.70 0 0 0', '0.04 0.06 1.00', frame_c, False),
        ('win2_mull', '1.78 3.03 1.70 0 0 0', '0.04 0.06 1.00', frame_c, False),
        ('wall_s_curb', '0.50 -2.35 0.14 0 0 0', '5.84 0.08 0.28', (0.76, 0.78, 0.80, 1.0), True),
        ('wall_s_glass', '0.50 -2.35 0.46 0 0 0', '5.76 0.02 0.36', glass_c, False),
        ('up_cab_a', '3.16 -1.05 2.02 0 0 0', '0.36 1.75 0.56', (0.85, 0.87, 0.89, 1.0), False),
        ('up_cab_door1', '2.97 -1.48 2.02 0 0 0', '0.02 0.82 0.50', (0.76, 0.80, 0.84, 1.0), False),
        ('up_cab_door2', '2.97 -0.62 2.02 0 0 0', '0.02 0.82 0.50', (0.76, 0.80, 0.84, 1.0), False),
        ('zone_a_n', '1.55 -0.60 0.0015 0 0 0', '0.96 0.05 0.003', warn_y, False),
        ('zone_a_s', '1.55 -1.50 0.0015 0 0 0', '0.96 0.05 0.003', warn_y, False),
        ('zone_a_w', '1.09 -1.05 0.0015 0 0 0', '0.05 0.90 0.003', warn_y, False),
        ('zone_b_w', '-1.10 1.25 0.0015 0 0 0', '0.05 0.96 0.003', warn_y, False),
        ('zone_b_e', '-0.20 1.25 0.0015 0 0 0', '0.05 0.96 0.003', warn_y, False),
        ('zone_b_s', '-0.65 0.79 0.0015 0 0 0', '0.90 0.05 0.003', warn_y, False),
        ('lane_south', '0.02 -1.05 0.0012 0 0 0', '2.10 0.06 0.002', lane_c, False),
        ('lane_detour', '-0.05 -1.65 0.0012 0 0 0', '2.20 0.04 0.002', (0.55, 0.78, 0.65, 1.0), False),
        ('lane_west', '-1.15 -0.35 0.0012 0 0 0', '0.06 2.60 0.002', lane_c, False),
        ('lane_north', '-0.90 0.95 0.0012 0 0 0', '0.56 0.06 0.002', lane_c, False),
    ]
    for gx in (-2.0, -1.0, 0.0, 1.0, 2.0, 3.0):
        boxes.append((f'grid_x_{gx}', f'{gx:.1f} 0.35 0.0006 0 0 0', '0.015 5.30 0.001', grid_c, False))
    for gy in (-2.0, -1.0, 0.0, 1.0, 2.0):
        boxes.append((f'grid_y_{gy}', f'0.50 {gy:.1f} 0.0006 0 0 0', '5.70 0.015 0.001', grid_c, False))
    return _static_model('lab_room_shell', boxes=boxes)


def build_station_a_opentrons():
    top_z = BENCH_TOP_Z
    bx, by = 2.869, -1.05
    slate = (0.30, 0.33, 0.37, 1.0)
    cab = (0.86, 0.88, 0.90, 1.0)
    drawer = (0.78, 0.81, 0.84, 1.0)
    dark = (0.14, 0.16, 0.19, 1.0)
    silver = (0.70, 0.73, 0.76, 1.0)
    acrylic = (0.28, 0.68, 0.82, 0.35)
    screen = (0.10, 0.45, 0.65, 1.0)
    boxes = [
        ('top', f'{bx:.4f} {by:.4f} {top_z - 0.025:.4f} 0 0 0', '0.862 1.90 0.050', slate, True),
        ('body', f'{bx + 0.03:.4f} {by:.4f} {(top_z - 0.05) * 0.5 + 0.05:.4f} 0 0 0', '0.78 1.84 0.83', cab, True),
        ('kick', f'{bx + 0.06:.4f} {by:.4f} 0.05 0 0 0', '0.72 1.82 0.10', dark, False),
        ('dr1', '2.495 -1.62 0.66 0 0 0', '0.02 0.52 0.24', drawer, False),
        ('dr2', '2.495 -1.62 0.36 0 0 0', '0.02 0.52 0.28', drawer, False),
        ('dr3', '2.495 -0.48 0.66 0 0 0', '0.02 0.52 0.24', drawer, False),
        ('dr4', '2.495 -0.48 0.36 0 0 0', '0.02 0.52 0.28', drawer, False),
        ('ot_base', f'2.86 -0.42 {top_z + 0.045:.4f} 0 0 0', '0.48 0.46 0.09', dark, True),
        ('ot_hood', f'2.86 -0.42 {top_z + 0.56:.4f} 0 0 0', '0.48 0.46 0.12', (0.20, 0.23, 0.28, 1.0), True),
        ('ot_p1', f'2.63 -0.64 {top_z + 0.30:.4f} 0 0 0', '0.03 0.03 0.46', silver, False),
        ('ot_p2', f'2.63 -0.20 {top_z + 0.30:.4f} 0 0 0', '0.03 0.03 0.46', silver, False),
        ('ot_p3', f'3.09 -0.64 {top_z + 0.30:.4f} 0 0 0', '0.03 0.03 0.46', silver, False),
        ('ot_p4', f'3.09 -0.20 {top_z + 0.30:.4f} 0 0 0', '0.03 0.03 0.46', silver, False),
        ('ot_glass_f', f'2.63 -0.42 {top_z + 0.30:.4f} 0 0 0', '0.01 0.42 0.42', acrylic, False),
        ('ot_glass_s', f'2.86 -0.64 {top_z + 0.30:.4f} 0 0 0', '0.44 0.01 0.42', acrylic, False),
        ('ot_gantry', f'2.86 -0.42 {top_z + 0.42:.4f} 0 0 0', '0.06 0.40 0.05', silver, False),
        ('ot_head', f'2.82 -0.44 {top_z + 0.33:.4f} 0 0 0', '0.08 0.07 0.16', (0.12, 0.56, 0.78, 1.0), False),
        ('ot_tiprack1', f'2.84 -0.32 {top_z + 0.11:.4f} 0 0 0', '0.11 0.08 0.05', (0.16, 0.58, 0.72, 1.0), False),
        ('ot_tiprack2', f'2.84 -0.52 {top_z + 0.11:.4f} 0 0 0', '0.11 0.08 0.05', (0.20, 0.42, 0.76, 1.0), False),
        ('ot_screen', f'2.60 -0.27 {top_z + 0.55:.4f} 0 -0.25 0', '0.02 0.14 0.09', screen, False),
        ('waste_bin', f'2.74 -1.78 {top_z + 0.12:.4f} 0 0 0', '0.16 0.16 0.24', (0.94, 0.76, 0.10, 1.0), False),
        ('reag_tray', f'2.95 -1.56 {top_z + 0.02:.4f} 0 0 0', '0.22 0.28 0.04', (0.62, 0.66, 0.70, 1.0), False),
    ]
    cyls = [
        ('bot_amber1', f'2.92 -1.48 {top_z + 0.11:.4f} 0 0 0', 0.032, 0.14, (0.64, 0.32, 0.08, 1.0), False),
        ('bot_amber2', f'2.92 -1.58 {top_z + 0.10:.4f} 0 0 0', 0.028, 0.12, (0.64, 0.32, 0.08, 1.0), False),
        ('bot_blue1', f'3.00 -1.52 {top_z + 0.12:.4f} 0 0 0', 0.030, 0.16, (0.18, 0.46, 0.78, 1.0), False),
        ('bot_clear1', f'3.00 -1.63 {top_z + 0.09:.4f} 0 0 0', 0.024, 0.11, (0.78, 0.88, 0.92, 0.8), False),
    ]
    return _static_model('station_a_opentrons_bench', boxes=boxes, cyls=cyls)


def build_station_b_dynapro():
    top_z = BENCH_TOP_Z
    bx, by = -0.65, 2.559
    slate = (0.30, 0.33, 0.37, 1.0)
    cab = (0.86, 0.88, 0.90, 1.0)
    drawer = (0.78, 0.81, 0.84, 1.0)
    dark = (0.14, 0.16, 0.19, 1.0)
    navy = (0.14, 0.24, 0.44, 1.0)
    white = (0.93, 0.94, 0.96, 1.0)
    boxes = [
        ('top', f'{bx:.4f} {by:.4f} {top_z - 0.025:.4f} 0 0 0', '2.14 0.842 0.050', slate, True),
        ('body', f'{bx:.4f} {by + 0.03:.4f} {(top_z - 0.05) * 0.5 + 0.05:.4f} 0 0 0', '2.08 0.76 0.83', cab, True),
        ('kick', f'{bx:.4f} {by + 0.06:.4f} 0.05 0 0 0', '2.04 0.70 0.10', dark, False),
        ('dr1', '-1.32 2.195 0.52 0 0 0', '0.56 0.02 0.56', drawer, False),
        ('dr2', '0.02 2.195 0.52 0 0 0', '0.56 0.02 0.56', drawer, False),
        ('dp_body', f'-1.32 2.56 {top_z + 0.15:.4f} 0 0 0', '0.40 0.44 0.30', white, True),
        ('dp_stripe', f'-1.32 2.338 {top_z + 0.25:.4f} 0 0 0', '0.40 0.01 0.06', navy, False),
        ('dp_chamber', f'-1.32 2.335 {top_z + 0.12:.4f} 0 0 0', '0.16 0.02 0.14', (0.24, 0.28, 0.34, 1.0), False),
        ('dp_led', f'-1.18 2.335 {top_z + 0.25:.4f} 0 0 0', '0.06 0.015 0.02', (0.15, 0.88, 0.38, 1.0), False),
        ('dp_optics', f'-1.32 2.74 {top_z + 0.24:.4f} 0 0 0', '0.26 0.10 0.16', navy, False),
        ('pc_stand', f'0.06 2.66 {top_z + 0.09:.4f} 0 0 0', '0.16 0.14 0.18', dark, False),
        ('pc_bezel', f'0.06 2.64 {top_z + 0.30:.4f} 0 0 0', '0.46 0.03 0.28', dark, False),
        ('pc_screen', f'0.06 2.622 {top_z + 0.30:.4f} 0 0 0', '0.42 0.01 0.24', (0.10, 0.22, 0.36, 1.0), False),
        ('pc_curve', f'0.06 2.615 {top_z + 0.28:.4f} 0 0 0', '0.32 0.005 0.04', (0.20, 0.82, 0.64, 1.0), False),
        ('pc_kb', f'0.06 2.38 {top_z + 0.012:.4f} 0 0 0', '0.34 0.13 0.024', (0.22, 0.24, 0.27, 1.0), False),
    ]
    return _static_model('station_b_dynapro_bench', boxes=boxes)


def build_central_island():
    cx, cy, top_z = 0.225, 0.05, 0.88
    slate = (0.28, 0.32, 0.36, 1.0)
    cab = (0.84, 0.86, 0.88, 1.0)
    dark = (0.16, 0.18, 0.21, 1.0)
    steel = (0.68, 0.72, 0.75, 1.0)
    boxes = [
        ('island_top', f'{cx:.3f} {cy:.3f} {top_z - 0.025:.3f} 0 0 0', '1.05 0.60 0.05', slate, True),
        ('island_cab', f'{cx:.3f} {cy:.3f} 0.46 0 0 0', '0.96 0.52 0.74', cab, True),
        ('island_kick', f'{cx:.3f} {cy:.3f} 0.045 0 0 0', '0.90 0.46 0.09', dark, False),
        ('riser_l', f'-0.22 {cy:.3f} {top_z + 0.22:.3f} 0 0 0', '0.04 0.05 0.44', steel, False),
        ('riser_r', f'0.67 {cy:.3f} {top_z + 0.22:.3f} 0 0 0', '0.04 0.05 0.44', steel, False),
        ('riser_shelf', f'{cx:.3f} {cy:.3f} {top_z + 0.42:.3f} 0 0 0', '0.96 0.22 0.03', steel, False),
        ('cent_base', f'-0.06 -0.06 {top_z + 0.09:.3f} 0 0 0', '0.24 0.24 0.18', (0.92, 0.93, 0.95, 1.0), False),
        ('cent_lid', f'-0.06 -0.06 {top_z + 0.19:.3f} 0 0 0', '0.22 0.22 0.04', (0.18, 0.46, 0.76, 1.0), False),
        ('lap_base', f'0.48 -0.08 {top_z + 0.01:.3f} 0 0 0', '0.28 0.20 0.02', steel, False),
        ('lap_scr', f'0.48 0.02 {top_z + 0.10:.3f} -0.2 0 0', '0.28 0.015 0.18', (0.12, 0.24, 0.36, 1.0), False),
    ]
    cyls = [
        ('isl_b1', f'-0.06 0.05 {top_z + 0.50:.3f} 0 0 0', 0.028, 0.13, (0.68, 0.32, 0.08, 1.0), False),
        ('isl_b2', f'0.06 0.05 {top_z + 0.51:.3f} 0 0 0', 0.030, 0.15, (0.16, 0.54, 0.68, 1.0), False),
        ('isl_b3', f'0.22 0.05 {top_z + 0.49:.3f} 0 0 0', 0.025, 0.11, (0.86, 0.28, 0.22, 1.0), False),
        ('isl_b4', f'0.40 0.05 {top_z + 0.51:.3f} 0 0 0', 0.032, 0.15, (0.20, 0.64, 0.40, 1.0), False),
        ('st1_seat', '0.92 0.08 0.54 0 0 0', 0.16, 0.05, (0.18, 0.20, 0.24, 1.0), True),
        ('st1_stem', '0.92 0.08 0.27 0 0 0', 0.03, 0.50, steel, False),
        ('st1_base', '0.92 0.08 0.04 0 0 0', 0.18, 0.04, dark, True),
        ('st2_seat', '0.48 0.52 0.54 0 0 0', 0.16, 0.05, (0.18, 0.20, 0.24, 1.0), True),
        ('st2_stem', '0.48 0.52 0.27 0 0 0', 0.03, 0.50, steel, False),
        ('st2_base', '0.48 0.52 0.04 0 0 0', 0.18, 0.04, dark, True),
    ]
    return _static_model('central_lab_island', boxes=boxes, cyls=cyls)


def build_fume_hood_and_cabinets():
    hood_w = (0.90, 0.91, 0.93, 1.0)
    chamber = (0.96, 0.97, 0.94, 1.0)
    sash = (0.64, 0.84, 0.92, 0.35)
    dark = (0.22, 0.25, 0.29, 1.0)
    osha_y = (0.95, 0.78, 0.10, 1.0)
    warn_r = (0.82, 0.16, 0.14, 1.0)
    steel = (0.72, 0.75, 0.78, 1.0)
    boxes = [
        ('fh_base', '1.85 2.55 0.45 0 0 0', '1.40 0.84 0.90', (0.80, 0.83, 0.86, 1.0), True),
        ('fh_deck', '1.85 2.55 0.92 0 0 0', '1.40 0.86 0.05', dark, True),
        ('fh_back', '1.85 2.93 1.58 0 0 0', '1.38 0.08 1.28', chamber, True),
        ('fh_side_l', '1.20 2.55 1.58 0 0 0', '0.10 0.84 1.28', hood_w, True),
        ('fh_side_r', '2.50 2.55 1.58 0 0 0', '0.10 0.84 1.28', hood_w, True),
        ('fh_crown', '1.85 2.55 2.22 0 0 0', '1.40 0.86 0.22', hood_w, False),
        ('fh_sash', '1.85 2.15 1.68 0 0 0', '1.22 0.02 0.62', sash, False),
        ('fh_sash_bar', '1.85 2.14 1.37 0 0 0', '1.22 0.04 0.04', dark, False),
        ('fh_panel', '2.50 2.12 1.25 0 0 0', '0.09 0.02 0.22', (0.14, 0.48, 0.68, 1.0), False),
        ('flam_body', '-2.09 -0.25 0.82 0 0 0', '0.46 0.90 1.64', osha_y, True),
        ('flam_stripe', '-1.855 -0.25 1.38 0 0 0', '0.01 0.82 0.14', warn_r, False),
        ('flam_seam', '-1.855 -0.25 0.82 0 0 0', '0.01 0.015 1.50', dark, False),
        ('sh_p1', '-2.30 0.37 0.92 0 0 0', '0.03 0.03 1.84', steel, True),
        ('sh_p2', '-2.30 1.33 0.92 0 0 0', '0.03 0.03 1.84', steel, True),
        ('sh_p3', '-1.90 0.37 0.92 0 0 0', '0.03 0.03 1.84', steel, True),
        ('sh_p4', '-1.90 1.33 0.92 0 0 0', '0.03 0.03 1.84', steel, True),
        ('sh_t1', '-2.10 0.85 0.22 0 0 0', '0.42 0.98 0.03', steel, True),
        ('sh_t2', '-2.10 0.85 0.72 0 0 0', '0.42 0.98 0.03', steel, False),
        ('sh_t3', '-2.10 0.85 1.22 0 0 0', '0.42 0.98 0.03', steel, False),
        ('sh_t4', '-2.10 0.85 1.72 0 0 0', '0.42 0.98 0.03', steel, False),
        ('sh_box1', '-2.10 0.62 0.38 0 0 0', '0.28 0.32 0.28', (0.24, 0.50, 0.74, 1.0), False),
        ('sh_box2', '-2.10 1.06 0.36 0 0 0', '0.26 0.30 0.24', (0.86, 0.88, 0.90, 1.0), False),
    ]
    cyls = [
        ('fh_duct', '1.85 2.75 2.48 0 0 0', 0.14, 0.36, steel, False),
        ('fh_f1', '1.58 2.56 1.05 0 0 0', 0.055, 0.20, (0.20, 0.68, 0.82, 0.85), False),
        ('fh_f2', '1.86 2.52 1.03 0 0 0', 0.048, 0.16, (0.90, 0.52, 0.16, 0.85), False),
        ('fh_f3', '2.10 2.58 1.07 0 0 0', 0.060, 0.24, (0.62, 0.30, 0.10, 0.95), False),
        ('sh_b1', '-2.08 0.55 0.84 0 0 0', 0.045, 0.20, (0.64, 0.30, 0.08, 1.0), False),
        ('sh_b2', '-2.08 0.72 0.84 0 0 0', 0.045, 0.20, (0.18, 0.52, 0.76, 1.0), False),
        ('sh_b3', '-2.08 0.95 0.84 0 0 0', 0.050, 0.22, (0.24, 0.68, 0.42, 1.0), False),
        ('sh_b4', '-2.08 0.62 1.34 0 0 0', 0.042, 0.18, (0.82, 0.22, 0.20, 1.0), False),
        ('sh_b5', '-2.08 0.92 1.34 0 0 0', 0.048, 0.20, (0.92, 0.76, 0.14, 1.0), False),
    ]
    return _static_model('lab_fume_hood_and_cabinets', boxes=boxes, cyls=cyls)


def build_low_spill_obstacle(wide_block: bool = False, tray_y: float = -1.02, tray_x: float = -0.05):
    """Low spill tray h = 0.215 m: above /sim/scan_low (z=0.18), below /sim/scan (z=0.25)."""
    if wide_block:
        boxes = [
            ('tray_base', f'{tray_x:.3f} -1.28 0.1075 0 0 0', '0.34 1.16 0.215', (0.96, 0.74, 0.08, 1.0), True),
            ('tray_stripe', f'{tray_x + 0.172:.3f} -1.28 0.15 0 0 0', '0.01 1.12 0.06', (0.12, 0.12, 0.12, 1.0), False),
        ]
        cyls = [
            ('drum1', f'{tray_x:.3f} -0.95 0.11 0 0 0', 0.09, 0.20, (0.18, 0.48, 0.78, 1.0), False),
            ('drum2', f'{tray_x:.3f} -1.30 0.11 0 0 0', 0.09, 0.20, (0.82, 0.24, 0.18, 1.0), False),
            ('drum3', f'{tray_x:.3f} -1.62 0.11 0 0 0', 0.09, 0.20, (0.20, 0.62, 0.38, 1.0), False),
        ]
    else:
        boxes = [
            ('tray_base', f'{tray_x:.3f} {tray_y:.3f} 0.1075 0 0 0', '0.34 0.34 0.215', (0.96, 0.74, 0.08, 1.0), True),
            ('tray_stripe', f'{tray_x + 0.172:.3f} {tray_y:.3f} 0.15 0 0 0', '0.01 0.30 0.06', (0.12, 0.12, 0.12, 1.0), False),
        ]
        cyls = [
            ('drum1', f'{tray_x:.3f} {tray_y + 0.07:.3f} 0.11 0 0 0', 0.065, 0.20, (0.18, 0.48, 0.78, 1.0), False),
            ('drum2', f'{tray_x:.3f} {tray_y - 0.07:.3f} 0.11 0 0 0', 0.065, 0.20, (0.82, 0.24, 0.18, 1.0), False),
        ]
    return _static_model('low_spill_tray_obstacle', boxes=boxes, cyls=cyls)


def build_chemistry_lab_world(world_name, robot_model, tube_model, cameras=(), *,
                              wide_low_block: bool = False, tray_y: float = -1.02,
                              tray_x: float = -0.05, hole_mode: str = 'slotted',
                              physical_neighbor_tubes: bool = False,
                              include_low_tray: bool = True):
    rack_a, _ = build_station_rack(
        'station_a_rack', STATION_A_POSE[0], STATION_A_POSE[1],
        yaw=STATION_A_POSE[2], remove_tubes=('tube1', 'tube2'),
        hole_mode=hole_mode, physical_neighbor_tubes=physical_neighbor_tubes,
        active_slots=(1, 2) if hole_mode == 'drawing_15_6mm' else None,
    )
    rack_b, _ = build_station_rack(
        'station_b_rack', STATION_B_POSE[0], STATION_B_POSE[1],
        yaw=STATION_B_POSE[2], remove_tubes=('tube1',),
        hole_mode=hole_mode, physical_neighbor_tubes=physical_neighbor_tubes,
        active_slots=(1,) if hole_mode == 'drawing_15_6mm' else None,
    )
    extras = [
        robot_model,
        build_lab_room(),
        build_station_a_opentrons(),
        build_station_b_dynapro(),
        build_central_island(),
        build_fume_hood_and_cabinets(),
    ]
    if include_low_tray:
        extras.append(build_low_spill_obstacle(wide_block=wide_low_block, tray_y=tray_y, tray_x=tray_x))
    extras.extend([
        rack_a,
        rack_b,
        tube_model,
    ])
    world = build_base_world(world_name, extra_models=extras, cameras=cameras)
    world.find('world').append(ET.fromstring("""<light name="lab_fill" type="directional">
      <direction>0.45 -0.35 -1</direction><diffuse>0.42 0.44 0.48 1</diffuse>
      <cast_shadows>false</cast_shadows>
    </light>"""))
    return world
