"""ATOM bench probe, dimensions in mm. Run with CadQuery 2.6.1 from any directory."""
from pathlib import Path
import argparse
import json
import sys

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "print_pack"))
from export_stls import check_mesh
sys.path.insert(0, str(HERE.parents[1] / "backplate/v2"))
from render_cad import render


def cylinder(start, end, radius):
    return cq.Solid.makeCylinder(radius, end - start, (start, 0, 0), (1, 0, 0))


def cross_hole(x, z, radius, width):
    return cq.Solid.makeCylinder(radius, width, (x, -width / 2, z), (0, 1, 0))


def block(x1, x2, width, bottom, top):
    return cq.Solid.makeBox(x2 - x1, width, top - bottom, (x1, -width / 2, bottom))


def housing(width, gap):
    body = block(0, 84, width, -11, 11)
    body = body.fuse(block(41, 45, width + 7, -12, 12))
    body = body.fuse(block(18, 39, 13, 10, 19))
    body = body.cut(cylinder(-1, 13, 4 + gap)).cut(cylinder(12, 85, 7.9 + gap))
    # Two cheeks support the switch. Slots permit vertical trimming of lever stroke.
    body = body.cut(block(18, 39, 6.3, 5, 20))
    for x in (26.9, 33.4):
        slot = block(x - 1.1, x + 1.1, 16, 12.6, 16.4)
        for height in (12.6, 16.4):
            slot = slot.fuse(cross_hole(x, height, 1.1, 16))
        body = body.cut(slot)
    return body.cut(cross_hole(77, 0, 1.7, width + 2)).clean()


def piston(projection):
    # The rear taper raises the switch lever. A constant-radius land follows.
    shaft = cylinder(-projection, 12, 4)
    land = cylinder(12, 17, 7.9)
    ramp = cq.Solid.makeCone(7.9, 4.6, 7, (17, 0, 0), (1, 0, 0))
    pilot = cylinder(24, 27, 2.5)
    return shaft.fuse(land, ramp, pilot).cut(cylinder(-projection - 1, -projection + 9, 1.25)).clean()


def tip(projection, diameter):
    # M3 tapping pilots are unthreaded in the model. Contact end remains closed.
    base = cylinder(-projection - 5, -projection, 4)
    pad = cylinder(-projection - 13, -projection - 5, diameter / 2)
    rounded = cq.Workplane(obj=base.fuse(pad).clean()).edges("<X").fillet(0.9).val()
    return rounded.cut(cylinder(-projection - 7, -projection + 1, 1.25))


def switch_reference(height):
    # Simplified D2F-01FL contact position, with its lever shown at nominal OP.
    case = block(23.8, 36.5, 5.8, height - 5, height + 1.5)
    for x in (26.9, 33.4):
        case = case.cut(cross_hole(x, height, 1.05, 8))
    lever = (cq.Workplane("XZ").polyline([(23, height - 6.8), (35.8, height - 5),
                                         (35.8, height - 4.7), (23, height - 6.5)])
             .close().extrude(1.5, both=True).val())
    return case.fuse(lever).clean()


def spring_reference(length):
    # Visual envelope only. The pitch and turn count are illustrative.
    helix = cq.Wire.makeHelix((length - 0.8) / 9, length - 0.8, 3.6)
    coil = cq.Workplane("XZ").center(3.6, 0).circle(0.4).sweep(helix).val()
    return coil.rotate((0, 0, 0), (0, 1, 0), 90).translate((24.4, 0, 0))


def export_part(shape, path):
    assert shape.isValid() and len(shape.Solids()) == 1, path
    box = shape.BoundingBox()
    dims = np.array([box.xlen, box.ylen, box.zlen])
    mesh = shape.translate((-box.xmin, -box.ymin, -box.zmin))
    assert mesh.exportStl(str(path), tolerance=0.015, angularTolerance=0.08, relative=False)
    return check_mesh(path, dims, shape.Volume())


def build(params, out):
    width = params["grip_width_mm"]
    reach = params["shaft_projection_mm"]
    gap = params["guide_radial_gap_mm"]
    height = params["switch_hole_height_mm"]
    spacer = params["spacer_mm"]
    diameters = params["tip_diameters_mm"]
    selected = params["tip_diameter_mm"]
    if not (21 <= width <= 32 and 16 <= reach <= 45 and 0.15 <= gap <= 0.45):
        raise ValueError("Use grip 21–32, projection 16–45 and radial clearance 0.15–0.45 mm")
    if not (12.6 <= height <= 16.4 and spacer in (0, 2, 4)):
        raise ValueError("Use slot height 12.6–16.4 and one 0/2/4 mm spacer")
    if selected not in diameters or not all(5 <= d <= 16 for d in diameters):
        raise ValueError("Include the selected tip in the 5–16 mm diameter set")
    out.mkdir(parents=True, exist_ok=True)
    mesh_dir = out / "stl"
    mesh_dir.mkdir(exist_ok=True)
    body = housing(width, gap)
    rod = piston(reach)
    plug = cylinder(36, 52, 2.5).fuse(cylinder(52, 84, 7.8)).cut(cross_hole(77, 0, 1.7, 20))
    parts = {"body": body, "piston": rod, "rear_plug": plug}
    for d in diameters:
        parts[f"tip_{d:g}"] = tip(reach, d)
    for thickness in (2, 4):
        parts[f"shim_{thickness}"] = cylinder(52 - thickness, 52, 7.5).cut(cylinder(47, 53, 2.8))
    checks = {name: export_part(part, mesh_dir / f"{name}.stl") for name, part in parts.items()}
    nose = parts[f"tip_{selected:g}"]
    rear = [plug] + ([parts[f"shim_{spacer}"]] if spacer else [])
    for depth in (0, 2, 4, 6, 8):
        moving = cq.Compound.makeCompound([rod, nose]).translate((depth, 0, 0))
        for fixed in [body, *rear]:
            assert moving.intersect(fixed).Volume() < 1e-5, depth
    assert body.intersect(plug).Volume() < 1e-5
    switch = switch_reference(height)
    assert switch.intersect(body).Volume() < 1e-5
    coil = spring_reference(28 - spacer)
    blue = (0.17, 0.36, 0.55)
    orange = (0.98, 0.52, 0.12)
    grey = (0.65, 0.71, 0.75)
    dark = (0.14, 0.18, 0.23)
    teal = (0.12, 0.63, 0.57)
    items = {"body": (body, blue), "piston": (rod, orange), "tip": (nose, teal),
             "plug": (plug, dark), "spring_REF": (coil, grey), "switch_OP_REF": (switch, dark),
             "retaining_pin_REF": (cross_hole(77, 0, 1.5, width + 2), grey)}
    if spacer:
        items["shim"] = (rear[1], teal)
    for x in (26.9, 33.4):
        items[f"switch_pin_{x}_REF"] = (cross_hole(x, height, 0.95, 15), grey)
    assembly = cq.Assembly(name="ATOM_probe")
    for name, (part, color) in items.items():
        assert part.isValid(), name
        assembly.add(part, name=name, color=cq.Color(*color))
    assembly.export(str(out / "probe.step"))
    report = {"parameters": params, "units": "mm", "stl": checks,
              "rigid_samples_mm": [0, 2, 4, 6, 8], "spring_installed_mm": 28 - spacer,
              "spring_at_8_mm": 20 - spacer, "pilot_gap_at_8_mm": 1,
              "tip_x_mm": -reach - 13, "length_mm": 97 + reach,
              "scope": "Nominal rigid fit only. Switch travel, loads and real fit untested."}
    (out / "checks.json").write_text(json.dumps(report, indent=2) + "\n")
    # Cut the housing only. Top row complete, lower row exposes the working parts.
    display = []
    for name, (part, color) in items.items():
        display.append((part.translate((0, 0, 26)), color))
        if name == "body":
            section = cq.Solid.makeBox(100, 25, 50, (-1, -25, -20))
            part = part.cut(section)
        display.append((part.translate((0, 0, -26)), color))
    center = (71 - reach) / 2
    render(display, str(out / "probe.png"), (center - 54, -210, 68),
           (center, 0, 3), max(56, (97 + reach) * 0.43))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--params", type=Path, default=HERE / "parameters.json")
    parser.add_argument("--out", type=Path, default=HERE)
    args = parser.parse_args()
    build(json.loads(args.params.read_text()), args.out)
