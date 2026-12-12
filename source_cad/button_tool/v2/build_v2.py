"""V2 two-track cam prototype. X from tip to tail, Z toward switch, mm."""
import argparse
import json
import math
import sys
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "v1"))
from build import block, cross_hole, cylinder, export_part, spring_reference

# Radius vs unloaded axial station. Followers travel left in this coordinate.
CAM = [(12, 7.9), (13.5, 7.25), (16, 7.25), (18, 7.9), (21, 7.1),
       (23, 7.1), (24, 7.9), (29, 7.9), (32, 6.9), (38, 6.9),
       (39, 7.9), (42, 7.9)]
SENSE_X = 34
DETENT_X = 22.25
BALL_R = 2
OP = 5.5  # D2F-01F nominal operating position from mounting axis
FP = 5.90  # representative free position for this model
TRAVEL = 8
NAVY = (0.115, 0.255, 0.38)
GOLD = (0.97, 0.54, 0.10)
TEAL = (0.035, 0.64, 0.56)
STEEL = (0.70, 0.76, 0.82)
DARK = (0.16, 0.20, 0.26)
RED = (0.93, 0.19, 0.14)
COPPER = (0.86, 0.43, 0.17)


def follower(station):
    """Centre radius of a ball tangent to the upper envelope of all cam segments."""
    radii = []
    for (left, a), (right, b) in zip(CAM, CAM[1:]):
        slope = (b - a) / (right - left)
        tangent = station + BALL_R * slope / math.hypot(1, slope)
        contact = min(right, max(left, tangent))
        offset = contact - station
        if abs(offset) <= BALL_R:
            radii.append(a + slope * (contact - left) + math.sqrt(BALL_R**2 - offset**2))
    return max(radii)


def position(depth, p):
    upper = follower(SENSE_X - depth)
    lower = follower(DETENT_X - depth)
    axis = p["switch_axis_height_mm"]
    cap = max(axis - FP, upper + BALL_R)
    return dict(depth=depth, upper=upper, lower=lower, cap=cap,
                op_margin=cap - (axis - OP), free_gap=cap - upper - BALL_R,
                main_length=28 - p["spacer_mm"] - depth,
                lower_length=19 - p["detent_adjust_mm"] - lower - BALL_R - 1.8)


def vertical(x, bottom, top, radius):
    return cq.Solid.makeCylinder(radius, top - bottom, (x, 0, bottom))


def housing(p):
    width = p["grip_width_mm"]
    gap = p["guide_radial_gap_mm"]
    main = cq.Workplane(obj=block(0, 102, width, -11, 11)).edges("|X").fillet(3.2).val()
    shoulder = cq.Workplane(obj=block(47, 51, width + 7, -12, 12)).edges("|X").fillet(4).val()
    cheeks = cq.Workplane(obj=block(27, 45, 12.8, 10, 21)).edges("|Y and >Z").fillet(2).val()
    boss = (cq.Workplane("XZ").polyline([(14, -10), (30.5, -10), (27, -25),
                                          (17.5, -25)]).close().extrude(5.5, both=True).val())
    body = main.fuse(shoulder, cheeks, boss)
    for cut in (cylinder(-1, 13, 4 + gap), cylinder(12, 103, 7.9 + gap),
                vertical(DETENT_X, -26, -5, 2.1), vertical(SENSE_X, 5, 12, 2.1),
                block(26, 46, 6.2, 11, 23), cross_hole(95, 0, 1.7, width + 2)):
        body = body.cut(cut)
    for x in (32.7, 39.2):
        slot = block(x - 1.1, x + 1.1, 16, 16.6, 18)
        for h in (16.6, 18):
            slot = slot.fuse(cross_hole(x, h, 1.1, 16))
        body = body.cut(slot)
    return body.clean()


def camshaft(reach):
    profile = [(-reach, 0), (-reach, 4), (12, 4), *CAM, (42, 2.5), (45, 2.5), (45, 0)]
    part = cq.Workplane("XY").polyline(profile).close().revolve(360, (0, 0), (1, 0)).val()
    return part.cut(cylinder(-reach - 1, -reach + 9, 1.25))


def tip(reach, diameter):
    # All tips have a full shoulder bearing on the stop sleeve, even the 5 mm nose.
    shoulder = cylinder(-reach - 5, -reach, 6)
    pad = cylinder(-reach - 13, -reach - 5, diameter / 2)
    blank = cq.Workplane(obj=shoulder.fuse(pad).clean()).edges("<X").fillet(0.9).val()
    return blank.cut(cylinder(-reach - 7, -reach + 1, 1.25))


def socket_screw(x, h, width, radius):
    # Smooth core, separate nut, hex recess. Thread geometry omitted.
    y = width / 2
    head = cross_hole(x, h, radius * 1.85, 2 * radius).translate((0, -y - radius, 0))
    key = (cq.Workplane("XZ", origin=(x, -y - radius, h)).polygon(6, 2 * radius)
           .extrude(radius + 0.2).val())
    shank = cross_hole(x, h, radius, width + 3 * radius).translate((0, 1.5 * radius, 0))
    nut = (cq.Workplane("XZ", origin=(x, y, h)).polygon(6, 4.1 * radius)
           .extrude(-1.8 * radius).val().cut(shank))
    return shank.fuse(head).cut(key), nut


def lower_coil(length):
    wire = 0.35
    helix = cq.Wire.makeHelix((length - wire) / 7, length - wire, 1.55)
    return (cq.Workplane("XZ").center(1.55, 0).circle(wire / 2)
            .sweep(helix).val())


def fixed_parts(p):
    w = p["grip_width_mm"]
    reach = p["shaft_projection_mm"]
    h = p["switch_axis_height_mm"]
    shim = p["spacer_mm"]
    body = housing(p)
    rod = camshaft(reach)
    tail = cylinder(54, 70, 2.5).fuse(cylinder(70, 102, 7.8)).cut(cross_hole(95, 0, 1.7, 20))
    nose = tip(reach, p["tip_diameter_mm"])
    # Slide on after rear insertion. The tip shoulder carries the stop load.
    collar = cylinder(-reach, -TRAVEL, 6).cut(cylinder(-reach - 1, 0, 4.12))
    moving = {"01_tip": (nose, TEAL), "02_camshaft": (rod, GOLD),
              "03_stop_sleeve": (collar, NAVY),
              "04_M3_stud_core": (cylinder(-reach - 6, -reach + 6, 1.24), STEEL)}
    fixed = {"10_housing": (body, NAVY), "11_spring_seat": (tail, DARK)}
    if shim:
        fixed["12_preload_shim"] = (cylinder(70 - shim, 70, 7.5).cut(cylinder(65, 71, 2.8)), TEAL)
    # Switch body, separate follower, actuator and three terminals.
    case = cq.Workplane(obj=block(29.6, 42.3, 5.8, h - 5, h + 1.5)).edges("|Y").fillet(0.4).val()
    for x in (32.7, 39.2):
        case = case.cut(cross_hole(x, h, 1.03, 7))
    fixed["20_D2F_01F_case"] = (case.cut(block(33.34, 34.66, 3.1, h - 6, h - 3.7)), DARK)
    for x, pin in [(30.87, "COM"), (35.95, "NO"), (41.03, "NC")]:
        tab = block(x - 0.55, x + 0.55, 0.4, h + 1.5, h + 5)
        tab = tab.fuse(block(x - 0.82, x + 0.82, 0.4, h + 1.5, h + 2.2))
        fixed["23_terminal_" + pin] = (tab, COPPER)
    for x, tag, z, width, r in [(32.7, "A", h, 12.8, 0.97), (39.2, "B", h, 12.8, 0.97),
                               (95, "tail", 0, w, 1.48)]:
        screw, nut = socket_screw(x, z, width, r)
        fixed["40_bolt_" + tag] = (screw, STEEL)
        fixed["41_nut_" + tag] = (nut, STEEL)
    seat = -19 + p["detent_adjust_mm"]
    adjuster = vertical(DETENT_X, seat - 6, seat, 2.08)
    socket = (cq.Workplane("XY", origin=(DETENT_X, 0, seat - 6.1)).polygon(6, 2.9)
              .extrude(2.1).val())
    fixed["33_M5_adjuster_core"] = (adjuster.cut(socket), DARK)
    return fixed, moving


def scene(fixed, moving, p, state):
    d = state["depth"]
    items = dict(fixed)
    for name, (shape, color) in moving.items():
        items[name] = (shape.translate((d, 0, 0)), color)
    items["13_return_spring"] = (spring_reference(state["main_length"]).translate((18 + d, 0, 0)), STEEL)
    items["21_signal_ball"] = (cq.Solid.makeSphere(2, (SENSE_X, 0, state["upper"]), angleDegrees1=-90), TEAL)
    top = state["cap"]
    items["22_actuator"] = (block(33.4, 34.6, 2.9, top, top + 1.3), RED)
    bottom = -state["lower"]
    items["30_detent_ball"] = (cq.Solid.makeSphere(2, (DETENT_X, 0, bottom), angleDegrees1=-90), COPPER)
    shoe = vertical(DETENT_X, bottom - 3.8, bottom - 2, 1.93)
    shoe = shoe.fuse(vertical(DETENT_X, bottom - 5.4, bottom - 3.8, 1.12))
    items["31_detent_seat"] = (shoe, GOLD)
    coil = lower_coil(state["lower_length"])
    items["32_detent_spring"] = (coil.translate((DETENT_X, 0, -18.825 + p["detent_adjust_mm"])), COPPER)
    return items


def section(items):
    cut = cq.Solid.makeBox(115, 30, 60, (-1, -30, -30))
    result = dict(items)
    for name in ("10_housing", "20_D2F_01F_case", "03_stop_sleeve"):
        part, color = result[name]
        if name == "03_stop_sleeve":
            part = part.cut(cut.translate((-60, 0, 0)))
        else:
            part = part.cut(cut)
        result[name] = part, color
    return result


def export(items, path):
    assembly = cq.Assembly(name=path.stem)
    for name, (part, color) in sorted(items.items()):
        assert part.isValid() and len(part.Solids()) == 1, name
        assembly.add(part, name=name, color=cq.Color(*color))
    assembly.export(str(path))
    loaded = cq.importers.importStep(str(path)).val()
    assert loaded.isValid() and len(loaded.Solids()) == len(items), path
    return len(items)


def verify(items):
    # Check every pair with overlapping bounding boxes, including both ball followers.
    boxes = {key: part.BoundingBox() for key, (part, _) in items.items()}
    pairs = 0
    for i, a in enumerate(items):
        for b in list(items)[i + 1:]:
            left, right = boxes[a], boxes[b]
            if any(getattr(left, axis + "min") >= getattr(right, axis + "max") - 1e-6
                   or getattr(right, axis + "min") >= getattr(left, axis + "max") - 1e-6
                   for axis in "xyz"):
                continue
            common = items[a][0].intersect(items[b][0]).Volume()
            if common > 1e-5:
                raise ValueError((a, b, common))
            pairs += 1
    return pairs


def build_v2(p, out):
    if not (21 <= p["grip_width_mm"] <= 32 and 16 <= p["shaft_projection_mm"] <= 45
            and 5 <= p["tip_diameter_mm"] <= 16 and 0.15 <= p["guide_radial_gap_mm"] <= 0.45
            and 17.16 <= p["switch_axis_height_mm"] <= 17.38
            and 0 <= p["detent_adjust_mm"] <= 0.5 and p["spacer_mm"] in (0, 2, 4)):
        raise ValueError("Outside the prototype parameter envelope")
    out.mkdir(exist_ok=True, parents=True)
    fixed, moving = fixed_parts(p)
    samples = [position(i / 100, p) for i in range(801)]
    trip = next(s for s in samples if s["op_margin"] >= 0)
    peak = max(samples, key=lambda s: s["lower"])
    assert samples[0]["free_gap"] > 0 and 0 < samples[-1]["op_margin"] < 0.25
    report = {"units": "mm", "parameters": p, "cam_samples": len(samples),
              "trigger": trip, "detent_peak": peak, "states": {},
              "limits": "Nominal rigid geometry only. No friction, tolerances, contact forces or switch internals."}
    for name, s in [("released", samples[0]), ("trip", trip), ("end", samples[-1])]:
        items = scene(fixed, moving, p, s)
        count = verify(items)
        solids = export(items, out / ("probe_" + name + ".step"))
        opened = section(items)
        if name == "trip":
            export(opened, out / "trigger_cutaway.step")
            cq.exporters.export(items["31_detent_seat"][0], str(out / "detent_seat.step"))
        report["states"][name] = dict(s, checked_pairs=count, step_solids=solids)
        print(name, report["states"][name], flush=True)
    mesh_dir = out / "stl"
    mesh_dir.mkdir(exist_ok=True)
    parts = {name: shape for name, (shape, _) in {**moving, **fixed}.items()
             if name[:2] in ("02", "03", "10", "11")}
    for d in sorted({5, 8, 12, p["tip_diameter_mm"]}):
        parts[f"tip_{d:g}"] = tip(p["shaft_projection_mm"], d)
    for t in [2, 4]:
        parts[f"shim_{t}"] = cylinder(70 - t, 70, 7.5).cut(cylinder(65, 71, 2.8))
    report["stl"] = {name: export_part(s, mesh_dir / (name + ".stl")) for name, s in parts.items()}
    (out / "checks.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--params", type=Path, default=HERE / "parameters.json")
    parser.add_argument("--out", type=Path, default=HERE)
    args = parser.parse_args()
    build_v2(json.loads(args.params.read_text()), args.out)
