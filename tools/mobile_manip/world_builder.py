"""Shared Gazebo Harmonic (DART) world builder for whole-robot mobile manipulation (M1 & M2).

Builds:
  - Unified movable whole robot from `atom_mobile_dart.urdf.xacro` (TRACER 2.0 +
    pedestal + 6-DOF UF850 + atom_gripper_gz + wrist sim_rgb + DiffDrive + controllers)
  - Physical lab workbenches carrying physically-colliding `small` racks (exact
    AprilTags 0..4, seat plate, slotted guide plates 28 mm above seat)
  - Dynamic 15 mm transfer tube (`15 g`, `mu=0.88`) under real `-9.81 m/s^2` gravity
  - Optional external observer cameras (side + overview, strictly for review/video)
"""
import copy
import math
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

WS_INSTALL = Path('/tmp/ws/install')
JAZZY_SHARE = Path('/jazzy_ws/install')
SMALL_REF_SDF = Path('/workspace/output/sightline_20261224/small_centre_seat.sdf')
TRACE_LIB = Path('/tmp/mobile_trace_build/libatom_mobile_trace.so')
HELPERS_LIB = Path('/tmp/dart_helpers_build/libdart_mimic_test_helpers.so')

# Offsets from base_link when parked nominally at a station:
# tool_flange standoff = (0.480, *, 1.080), matching a07_dynamic_loop shifted by (+0.480, 0, +1.080)
X_SHIFT = 0.480
Z_SHIFT = 1.080

SLOT2_Y_REL = -0.027500
SLOT1_Y_REL = +0.032500
TUBE_X_REL = 0.441050 + X_SHIFT      # 0.92105 m ahead of base_link
SEAT_TOP_Z = -0.041500 + Z_SHIFT     # 1.03850 m
GUIDE_TOP_Z = -0.013500 + Z_SHIFT    # 1.06650 m (+28 mm above seat)
BENCH_TOP_Z = -0.104500 + Z_SHIFT    # 0.97550 m
TUBE_LEN = 0.050
TUBE_RAD = 0.0075
TUBE_MASS = 0.015
TUBE_INIT_Z = SEAT_TOP_Z + TUBE_LEN * 0.5  # 1.06350 m


def resolve_mesh_uri(uri_text: str) -> str:
    for prefix in ('model://', 'package://'):
        if uri_text.startswith(prefix):
            pkg, rel = uri_text[len(prefix):].split('/', 1)
            for base in (WS_INSTALL, JAZZY_SHARE, Path('/opt/ros/jazzy')):
                cand = base / pkg / 'share' / pkg / rel
                if cand.is_file():
                    return cand.resolve().as_uri()
                cand2 = base / 'share' / pkg / rel
                if cand2.is_file():
                    return cand2.resolve().as_uri()
    return uri_text


def build_robot_model(spawn_xyz=(0.0, 0.0, 0.0005), spawn_yaw=0.0,
                      trace_path: Path = None, camera_rate: float = 2.0,
                      strip_gpu_lidars: bool = True,
                      finger_contact_model: str = 'v_cradle_pad'):
    if finger_contact_model not in ('v_cradle_pad', 'flat_audited'):
        raise ValueError(
            f'Unsupported finger_contact_model={finger_contact_model!r}; '
            "expected 'v_cradle_pad' or 'flat_audited'"
        )
    xacro_path = (
        WS_INSTALL / 'atom_mobile_description/share/atom_mobile_description/urdf/'
        'atom_mobile_dart.urdf.xacro'
    )
    urdf_xml = subprocess.check_output([
        'xacro', str(xacro_path),
        f'camera_update_rate:={camera_rate}',
        f'finger_contact_model:={finger_contact_model}',
    ])
    with tempfile.NamedTemporaryFile('wb', suffix='.urdf', delete=False) as tf:
        tf.write(urdf_xml)
        urdf_path = Path(tf.name)
    sdf_xml = subprocess.check_output(['gz', 'sdf', '-p', str(urdf_path)])
    urdf_path.unlink()

    sdf = ET.fromstring(sdf_xml)
    model = sdf.find('model')
    assert model is not None
    model.set('name', 'ATOM_MOBILE_DART')
    ET.SubElement(model, 'pose').text = (
        f'{spawn_xyz[0]:.6f} {spawn_xyz[1]:.6f} {spawn_xyz[2]:.6f} 0 0 {spawn_yaw:.6f}'
    )

    for uri_el in model.iter('uri'):
        if uri_el.text:
            uri_el.text = resolve_mesh_uri(uri_el.text)

    if strip_gpu_lidars:
        # Remove heavy Ogre2 gpu_lidar raycasters for software-rendered manipulation runs
        # (dual-layer LiDAR transport was separately stress-verified in A08).
        for link in model.findall('link'):
            for sensor in list(link.findall('sensor')):
                if sensor.get('type') == 'gpu_lidar':
                    link.remove(sensor)

    # Keep casters coplanar with wheels at Z=0 so chassis remains strictly level (0 deg pitch);
    # electronic wheel brake in atom::MobileTrace holds both drive wheels locked while parked.
    # Ensure Silicone 20A friction (mu=0.88) is explicitly present on all 4-segment finger
    # collisions (sdformat URDF parser only copies <gazebo><mu1> onto the first collision).
    for fname in ('left_finger', 'right_finger'):
        fl = model.find(f"link[@name='{fname}']")
        if fl is not None:
            for col in fl.findall('collision'):
                surf = col.find('surface')
                if surf is None:
                    surf = ET.SubElement(col, 'surface')
                fric = surf.find('friction')
                if fric is None:
                    fric = ET.SubElement(surf, 'friction')
                ode = fric.find('ode')
                if ode is None:
                    ode = ET.SubElement(fric, 'ode')
                for tag in ('mu', 'mu2'):
                    el = ode.find(tag)
                    if el is None:
                        el = ET.SubElement(ode, tag)
                    el.text = '0.88'

    # Give drive wheels high traction on floor so parked base has zero slip and driving is crisp
    for wname in ('left_wheel', 'right_wheel'):
        wl = model.find(f"link[@name='{wname}']")
        if wl is not None:
            for col in wl.findall('collision'):
                surf = col.find('surface')
                if surf is None:
                    surf = ET.SubElement(col, 'surface')
                fric = surf.find('friction')
                if fric is None:
                    fric = ET.SubElement(surf, 'friction')
                ode = fric.find('ode')
                if ode is None:
                    ode = ET.SubElement(fric, 'ode')
                for tag in ('mu', 'mu2'):
                    el = ode.find(tag)
                    if el is None:
                        el = ET.SubElement(ode, tag)
                    el.text = '1.5'

    if trace_path is not None:
        tr = ET.SubElement(model, 'plugin', filename=str(TRACE_LIB), name='atom::MobileTrace')
        ET.SubElement(tr, 'output_file').text = str(trace_path)
        ET.SubElement(tr, 'tube_model').text = 'transfer_tube'

    return model


def _build_drawing_15_6mm_guide_collisions(panel: ET.Element, active_slots=None):
    """Build drawing-exact 15.60 mm circular-hole guide plate collisions in DART.

    Matches hardware/试管架/v1/parameters.json:
      - thickness = 3.0 mm, guide_above_seat = 25.0 mm (z = -0.015 in rack local frame)
      - 5 holes at 60.0 mm pitch, exact diameter = 15.60 mm (r_in = 0.007800 m)
      - Modeled by 24 circumscribed tangent boxes on active transfer holes (and all 5 holes
        when active_slots is None) with exact r_in = 7.800 mm, max vertex delta +0.067 mm,
        zero intrusion inside 15.60 mm circle, plus solid front/rear/divider guide plate fill.
    """
    hx = 0.68105
    hz = -0.015
    thick = 0.003
    r_in = 0.007800  # Exact 15.60 mm drawing diameter / 2
    wall = 0.0040
    slot_ys = [-0.00184027533 + (2 - k) * 0.060 for k in range(5)]

    def _add_box(cname: str, pose_str: str, size_str: str, mu: str = '0.15'):
        panel.append(ET.fromstring(f"""
        <collision name="{cname}">
          <pose>{pose_str}</pose>
          <geometry><box><size>{size_str}</size></box></geometry>
          <surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>
        </collision>"""))

    # Circumscribed tangent faces around each of the 5 circular holes (exact 15.60 mm inscribed bore)
    for k, hy in enumerate(slot_ys):
        n_seg = 24 if (active_slots is None or k in active_slots) else 8
        seg_len = 2.0 * r_in * math.tan(math.pi / n_seg) + 0.0008
        for i in range(n_seg):
            ang = 2.0 * math.pi * i / n_seg
            cx = hx + (r_in + wall * 0.5) * math.cos(ang)
            cy = hy + (r_in + wall * 0.5) * math.sin(ang)
            _add_box(
                f'guide_hole{k}_seg{i:02d}_col',
                f'{cx:.6f} {cy:.6f} {hz:.6f} 0 0 {ang:.6f}',
                f'{wall:.6f} {seg_len:.6f} {thick:.6f}',
            )

    # Solid front & rear guide-plate deck outside hole radius (x in [0.64505, 0.71705])
    # Stop strictly at hx +/- 0.0085 m so deck strips never intrude into r = 7.80 mm bore.
    _add_box('guide_front_deck_col', '0.65880 -0.00184027533 -0.015 0 0 0', '0.02750 0.314 0.003')
    _add_box('guide_rear_deck_col', '0.70330 -0.00184027533 -0.015 0 0 0', '0.02750 0.314 0.003')
    # Solid inter-slot dividers between adjacent 15.60 mm rings
    for idx, (ya, yb) in enumerate(zip(slot_ys[:-1], slot_ys[1:])):
        ymid = 0.5 * (ya + yb)
        span_y = abs(ya - yb) - 0.0170  # 60 mm - 17 mm = 43 mm solid bridge
        _add_box(f'guide_div_{idx}_col', f'{hx:.6f} {ymid:.6f} {hz:.6f} 0 0 0', f'0.0170 {span_y:.6f} {thick:.6f}')
    # End bridges outside slot 0 (+Y) and slot 4 (-Y)
    _add_box('guide_end_l_col', f'{hx:.6f} {slot_ys[0] + 0.02275:.6f} {hz:.6f} 0 0 0', '0.0170 0.0285 0.003')
    _add_box('guide_end_r_col', f'{hx:.6f} {slot_ys[-1] - 0.02275:.6f} {hz:.6f} 0 0 0', '0.0170 0.0285 0.003')


def build_station_rack(name: str, base_x: float, base_y: float, *, yaw: float = 0.0,
                       remove_tubes=('tube1', 'tube2'), bench_color=(0.76, 0.78, 0.80),
                       hole_mode: str = 'slotted', physical_neighbor_tubes: bool = False,
                       active_slots=None):
    """Build a lab workbench + physically-colliding `small` rack for a station at (base_x, base_y, yaw).

    hole_mode:
      - 'slotted'       : legacy 20x21 mm rectangular simulation guide slots (M1/M2/M3 compatibility)
      - 'drawing_15_6mm': exact hardware/试管架/v1/parameters.json 15.60 mm circular holes (3 mm MDF)
    physical_neighbor_tubes:
      - True adds real DART cylinder collisions (`neighbor_tubeK_col`) to every occupied neighbor slot.
    """
    ref_root = ET.parse(SMALL_REF_SDF).getroot()
    rack = copy.deepcopy(ref_root.find("world/model[@name='small_visual_only']"))
    assert rack is not None
    rack.set('name', name)
    panel = rack.find("link[@name='panel']")
    for v in list(panel.findall('visual')):
        nm = v.get('name', '')
        if nm in remove_tubes or nm.startswith('decoy'):
            panel.remove(v)

    # Original small_centre_seat.sdf rack pose is (-0.24, -0.02565972467, 0.0).
    # Rotate by station yaw about (base_x, base_y) so it aligns identically with tool_flange!
    rx_loc = -0.24000000000 + X_SHIFT
    ry_loc = -0.02565972467
    c, s = math.cos(yaw), math.sin(yaw)
    rx = base_x + rx_loc * c - ry_loc * s
    ry = base_y + rx_loc * s + ry_loc * c
    rz = 0.0 + Z_SHIFT
    rack.find('pose').text = f'{rx:.9f} {ry:.9f} {rz:.9f} 0 0 {yaw:.9f}'

    # Base rack structural collisions (seat, front tag panel, left/right side walls)
    base_cols = [
        ('seat_col', '0.68105 -0.00184027533 -0.043 0 0 0', '0.072 0.314 0.003'),
        ('panel_col', '0.64375 -0.00184027533 -0.073 0 0 0', '0.003 0.320 0.063'),
        ('side_r_col', '0.68105 -0.16034027533 -0.055 0 0 0', '0.090 0.003 0.099'),
        ('side_l_col', '0.68105 0.15665972467 -0.055 0 0 0', '0.090 0.003 0.099'),
    ]
    for cname, cpose, csize in base_cols:
        mu_val = '0.6' if cname == 'seat_col' else '0.15'
        panel.append(ET.fromstring(f"""
        <collision name="{cname}">
          <pose>{cpose}</pose>
          <geometry><box><size>{csize}</size></box></geometry>
          <surface><friction><ode><mu>{mu_val}</mu><mu2>{mu_val}</mu2></ode></friction></surface>
        </collision>"""))

    if hole_mode == 'drawing_15_6mm':
        _build_drawing_15_6mm_guide_collisions(panel, active_slots=active_slots)
    elif hole_mode == 'slotted':
        slotted_cols = [
            ('guide_front_col', '0.65805 -0.00184027533 -0.015 0 0 0', '0.026 0.314 0.003'),
            ('guide_rear_col', '0.70405 -0.00184027533 -0.015 0 0 0', '0.026 0.314 0.003'),
            ('guide_div_mid_col', '0.68105 0.02815972467 -0.015 0 0 0', '0.020 0.040 0.003'),
            ('guide_div_r_col', '0.68105 -0.08584027533 -0.015 0 0 0', '0.020 0.146 0.003'),
            ('guide_div_l_col', '0.68105 0.11265972467 -0.015 0 0 0', '0.020 0.087 0.003'),
        ]
        for cname, cpose, csize in slotted_cols:
            panel.append(ET.fromstring(f"""
            <collision name="{cname}">
              <pose>{cpose}</pose>
              <geometry><box><size>{csize}</size></box></geometry>
              <surface><friction><ode><mu>0.15</mu><mu2>0.15</mu2></ode></friction></surface>
            </collision>"""))
    else:
        raise ValueError(f'Unknown hole_mode: {hole_mode}')

    if physical_neighbor_tubes:
        for v in list(panel.findall('visual')):
            nm = v.get('name', '')
            if nm.startswith('tube'):
                tpose = v.findtext('pose', '0 0 0 0 0 0')
                panel.append(ET.fromstring(f"""
                <collision name="neighbor_{nm}_col">
                  <pose>{tpose}</pose>
                  <geometry><cylinder><radius>{TUBE_RAD:.6f}</radius><length>{TUBE_LEN:.6f}</length></cylinder></geometry>
                  <surface><friction><ode><mu>0.4</mu><mu2>0.4</mu2></ode></friction></surface>
                </collision>"""))

    # Offline-audit-only Gazebo contact sensors on rack panel (never consumed by any controller!):
    #   (a) rack_guide_contact    : tube vs guide-plate wall collisions (all guide_*)
    #   (b) rack_seat_contact     : tube vs seat_col support contact
    #   (c) rack_neighbor_contact : ANY robot link or transfer_tube vs neighbor_tube*_col
    def _add_rack_contact_sensor(sensor_name: str, topic_suffix: str, col_names):
        if not col_names:
            return
        cols_xml = '\n'.join(f'          <collision>{cn}</collision>' for cn in col_names)
        panel.append(ET.fromstring(f"""
        <sensor name="{sensor_name}" type="contact">
          <always_on>true</always_on>
          <update_rate>1000</update_rate>
          <topic>/atom/audit/{name}/{topic_suffix}</topic>
          <contact>
{cols_xml}
          </contact>
        </sensor>"""))

    guide_cols = [c.get('name') for c in panel.findall('collision') if c.get('name', '').startswith('guide_')]
    _add_rack_contact_sensor('rack_guide_contact', 'guide_contact', guide_cols)
    _add_rack_contact_sensor('rack_seat_contact', 'seat_contact', ['seat_col'])
    if physical_neighbor_tubes:
        neighbor_cols = [
            c.get('name') for c in panel.findall('collision')
            if c.get('name', '').startswith('neighbor_tube')
        ]
        _add_rack_contact_sensor('rack_neighbor_contact', 'neighbor_contact', neighbor_cols)

    # Add lab workbench pedestal beneath rack (front edge X_world = base_x + 0.888 m,
    # flush with rack front panel -> +13.5 mm clearance to d435i_body and >0.54 m to TRACER bumper)
    bx_w = base_x + 1.088 * c  # depth 0.40 m -> local X in [0.888, 1.288]
    by_w = base_y + 1.088 * s
    bz_w = BENCH_TOP_Z * 0.5
    r_c, g_c, b_c = bench_color
    bench = ET.fromstring(f"""
    <model name="{name}_bench">
      <static>true</static>
      <pose>{bx_w:.6f} {by_w:.6f} {bz_w:.6f} 0 0 {yaw:.9f}</pose>
      <link name="bench_link">
        <collision name="bench_col">
          <geometry><box><size>0.40 0.56 {BENCH_TOP_Z:.6f}</size></box></geometry>
        </collision>
        <visual name="bench_vis">
          <geometry><box><size>0.40 0.56 {BENCH_TOP_Z:.6f}</size></box></geometry>
          <material>
            <ambient>{r_c} {g_c} {b_c} 1</ambient>
            <diffuse>{r_c} {g_c} {b_c} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>""")
    return rack, bench


def build_dynamic_tube(base_x: float, base_y: float, *, yaw: float = 0.0,
                       inject_drop_step: int = 0, inject_drop_force_z: float = -15.0):
    r, h, m = TUBE_RAD, TUBE_LEN, TUBE_MASS
    ixx = m * (3 * r * r + h * h) / 12.0
    izz = m * r * r / 2.0
    cy, sy = math.cos(yaw), math.sin(yaw)
    tx = base_x + TUBE_X_REL * cy - SLOT2_Y_REL * sy
    ty = base_y + TUBE_X_REL * sy + SLOT2_Y_REL * cy
    tz = TUBE_INIT_Z
    plugin_xml = ''
    if inject_drop_step > 0:
        plugin_xml = f"""
        <plugin filename="{HELPERS_LIB}" name="atom::PulseInjector">
          <link_name>tube_link</link_name>
          <force_y>0.0</force_y>
          <force_z>{inject_drop_force_z:.4f}</force_z>
          <start_step>{inject_drop_step}</start_step>
          <end_step>{inject_drop_step + 400}</end_step>
        </plugin>"""
    return ET.fromstring(f"""
    <model name="transfer_tube">
      <pose>{tx:.6f} {ty:.6f} {tz:.6f} 0 0 0</pose>
      <link name="tube_link">
        <inertial>
          <mass>{m:.6f}</mass>
          <inertia>
            <ixx>{ixx:.9f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{ixx:.9f}</iyy><iyz>0</iyz><izz>{izz:.9f}</izz>
          </inertia>
        </inertial>
        <collision name="tube_col">
          <geometry><cylinder><radius>{r:.6f}</radius><length>{h:.6f}</length></cylinder></geometry>
          <surface><friction><ode><mu>0.88</mu><mu2>0.88</mu2></ode></friction></surface>
        </collision>
        <visual name="tube_vis">
          <geometry><cylinder><radius>{r:.6f}</radius><length>{h:.6f}</length></cylinder></geometry>
          <material>
            <ambient>0.95 0.35 0.10 1</ambient>
            <diffuse>0.95 0.35 0.10 1</diffuse>
            <emissive>0.25 0.08 0.02 1</emissive>
          </material>
        </visual>
      </link>{plugin_xml}
    </model>""")


def build_floor():
    return ET.fromstring("""
    <model name="lab_floor">
      <static>true</static>
      <pose>0 0 -0.05 0 0 0</pose>
      <link name="floor_link">
        <collision name="floor_col">
          <geometry><box><size>20 20 0.10</size></box></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="floor_vis">
          <geometry><box><size>20 20 0.10</size></box></geometry>
          <material>
            <ambient>0.86 0.88 0.90 1</ambient>
            <diffuse>0.86 0.88 0.90 1</diffuse>
          </material>
        </visual>
      </link>
    </model>""")


def build_base_world(name: str, extra_models=(), cameras=()):
    sdf = ET.Element('sdf', version='1.10')
    world = ET.SubElement(sdf, 'world', name=name)
    ET.SubElement(world, 'gravity').text = '0 0 -9.81'
    phys = ET.SubElement(world, 'physics', name='1ms', type='dart')
    ET.SubElement(phys, 'max_step_size').text = '0.001'
    ET.SubElement(phys, 'real_time_factor').text = '0'
    ET.SubElement(world, 'plugin', filename='gz-sim-physics-system',
                  name='gz::sim::systems::Physics')
    ET.SubElement(world, 'plugin', filename='gz-sim-contact-system',
                  name='gz::sim::systems::Contact')
    ET.SubElement(world, 'plugin', filename='gz-sim-imu-system',
                  name='gz::sim::systems::Imu')
    sens = ET.SubElement(world, 'plugin', filename='gz-sim-sensors-system',
                         name='gz::sim::systems::Sensors')
    ET.SubElement(sens, 'render_engine').text = 'ogre2'
    world.append(ET.fromstring("""<scene>
      <ambient>0.68 0.70 0.74 1</ambient><background>0.84 0.88 0.93 1</background>
    </scene>"""))
    world.append(ET.fromstring("""<light name="key" type="directional">
      <direction>-0.55 0.45 -1</direction><diffuse>0.75 0.73 0.70 1</diffuse>
      <cast_shadows>false</cast_shadows>
    </light>"""))
    world.append(build_floor())
    for cam in cameras:
        world.append(cam)
    for m in extra_models:
        world.append(m)
    return sdf


def make_observer_cam(name: str, topic: str, pose_str: str,
                      width=640, height=480, hfov=1.0, rate=2.0):
    return ET.fromstring(f"""
    <model name="{name}">
      <static>true</static>
      <pose>{pose_str}</pose>
      <link name="obs_link">
        <sensor name="{name}" type="camera">
          <topic>{topic}</topic>
          <update_rate>{rate}</update_rate>
          <always_on>true</always_on>
          <camera>
            <horizontal_fov>{hfov}</horizontal_fov>
            <image><width>{width}</width><height>{height}</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>15</far></clip>
          </camera>
        </sensor>
      </link>
    </model>""")
