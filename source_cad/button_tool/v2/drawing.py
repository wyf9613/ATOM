"""Generate the annotated workshop plate from the V2 solids."""
import json
import os
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np
import vtk
from vtk.util.numpy_support import vtk_to_numpy

from build_v2 import HERE, fixed_parts, position, scene, section, export

FONT = FontProperties(fname=os.getenv("ATOM_CJK_FONT", "/System/Library/Fonts/STHeiti Medium.ttc"))
INK = "#19334a"
GREEN = "#007c72"
ORANGE = "#ad5315"
GREY = "#49647a"


def project(items, center, size, width, height, direction):
    renderer = vtk.vtkRenderer()
    renderer.SetBackground(1, 1, 1)
    for part, color in items.values():
        with tempfile.NamedTemporaryFile(suffix=".stl") as mesh:
            part.exportStl(mesh.name, tolerance=0.04, angularTolerance=0.18, relative=False)
            reader = vtk.vtkSTLReader()
            reader.SetFileName(mesh.name)
            reader.Update()
            poly = reader.GetOutput()
        normals = vtk.vtkPolyDataNormals()
        normals.SetInputData(poly)
        normals.SetFeatureAngle(35)
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(normals.GetOutputPort())
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        prop = actor.GetProperty()
        prop.SetColor(*color)
        prop.SetAmbient(0.24)
        prop.SetDiffuse(0.76)
        prop.SetSpecular(0.36)
        prop.SetSpecularPower(22)
        renderer.AddActor(actor)
    cam = renderer.GetActiveCamera()
    cam.SetPosition(*np.add(center, direction))
    cam.SetFocalPoint(*center)
    cam.SetViewUp(0, 0, 1)
    cam.ParallelProjectionOn()
    cam.SetParallelScale(size / 2)
    renderer.ResetCameraClippingRange()
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(True)
    window.SetSize(width, height)
    window.SetMultiSamples(4)
    window.AddRenderer(renderer)
    window.Render()
    capture = vtk.vtkWindowToImageFilter()
    capture.SetInput(window)
    capture.Update()
    pixels = vtk_to_numpy(capture.GetOutput().GetPointData().GetScalars())
    result = pixels.reshape(height, width, 3)[::-1].copy()
    window.Finalize()
    return result


def exploded(items):
    offsets = {"01": (-114, 0, 0), "02": (-69, 0, 0), "03": (-92, 0, 0),
               "04": (-103, 0, 0), "11": (91, 0, 0), "12": (76, 0, 0),
               "13": (65, 0, 0), "20": (0, 0, 27), "21": (0, 0, 14),
               "22": (0, 0, 23), "23": (0, 0, 31), "30": (0, 0, -21),
               "31": (0, 0, -26), "32": (0, 0, -31), "33": (0, 0, -37)}
    result = {}
    for key, (part, color) in items.items():
        delta = offsets.get(key[:2], (0, 0, 0))
        if key.startswith("40"):
            delta = (0, -30, 0)
        if key.startswith("41"):
            delta = (0, 22, 0)
        result[key] = part.translate(delta), color
    return result


def text(fig, x, y, label, pts, color=INK, align="left"):
    fig.text(x, y, label, fontproperties=FONT, size=pts, color=color, ha=align, va="center")


def plate():
    p = json.loads((HERE / "parameters.json").read_text())
    report = json.loads((HERE / "checks.json").read_text())
    fixed, moving = fixed_parts(p)
    trip = report["trigger"]["depth"]
    views = [scene(fixed, moving, p, position(depth, p)) for depth in (0, trip, 8)]
    export(exploded(views[0]), HERE / "exploded.step")
    fig = plt.figure(figsize=(15, 10), dpi=150, facecolor="white")
    text(fig, .04, .95, "ATOM   /   V2     双钢球触发机构", 23)
    text(fig, .96, .95, "纵剖面     ·     名义尺寸  mm     ·     台架原型", 13, GREY, "right")
    ax = fig.add_axes([.03, .49, .94, .42])
    iso = project(section(views[1]), (31, 0, -1), 52, 2820, 840, (-47, -230, 47))
    ax.imshow(iso)
    ax.axis("off")
    text(fig, .04, .87, "上方绿球推动红色柱塞，开关切换触点", 15, GREEN)
    text(fig, .04, .535, "下方铜色标记的钢球越峰，独立小弹簧提供触感", 14, ORANGE)
    text(fig, .96, .535, "右侧长弹簧负责轴向回位", 14, GREY, "right")
    labels = [("释放", "柱塞与球面留有间隙"), ("开关动作", "上球抬升，下球接近峰顶"),
              ("行程末端", "上球停在等径段，下球已越峰")]
    for i, (items, (title, note)) in enumerate(zip(views, labels)):
        left = .025 + .323 * i
        center = left + .152
        depth = (0, trip, 8)[i]
        text(fig, center, .45, f"{title}    {depth:.2f} mm", 16, INK, "center")
        ax = fig.add_axes([left, .086, .304, .34])
        parts = section(items)
        detail = {key: part for key, part in parts.items() if not key.startswith(("40_", "41_"))}
        image = project(detail, (28, 0, -1), 53, 1140, 850, (0, -200, 0))
        ax.imshow(image, extent=[28 - 53*114/170, 28 + 53*114/170, -27.5, 25.5])
        for x, z, color in [(34, 10.5, GREEN), (22.25, -9.5, ORANGE)]:
            ax.add_patch(plt.Circle((x, z), 3.75, fill=False, lw=1.35, color=color, linestyle="--"))
        ax.axis("off")
        text(fig, center, .064, note, 13, GREY, "center")
    fig.savefig(HERE / "trigger.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    plate()
