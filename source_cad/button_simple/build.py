"""Hand-assembled bench variants based on 156d28b V1. Dimensions in mm."""
from pathlib import Path
import json
import zipfile
import cadquery as cq

OUT = Path(__file__).resolve().parents[2] / 'output' / 'Button_simple'
AXES = (24.2, 30.7)
HEIGHT = 14.45  # indicative only, tune to actual switch
TRAVEL = 8


def axial(a, b, r):
    return cq.Solid.makeCylinder(r, b-a, (a, 0, 0), (1, 0, 0))


def cross(x, z, r, length):
    return cq.Solid.makeCylinder(r, length, (x, -length/2, z), (0, 1, 0))


def box(a, b, w, low, high):
    return cq.Solid.makeBox(b-a, w, high-low, (a, -w/2, low))


def housing():
    s = box(0, 84, 22, -11, 11).fuse(box(41,45,29,-12,12), box(17,38,13,10,20))
    s = s.cut(axial(-1,13,4.3)).cut(axial(12,85,8.2)).cut(cross(77,0,1.8,26))
    s = s.cut(box(17,38,6.35,4,21))
    for x in AXES:
        slot = box(x-1.2,x+1.2,16,13,17)
        for z in (13,17):
            slot = slot.fuse(cross(x,z,1.2,16))
        s = s.cut(slot)
    return s.clean()


def rod(d):
    nose = axial(-39,-31,d/2).fuse(axial(-31,12,4)).clean()
    nose = cq.Workplane(obj=nose).edges('<X').fillet(0.8).val()
    ramp = cq.Solid.makeCone(7.9,5,7,(19,0,0),(1,0,0))
    return nose.fuse(axial(12,19,7.9), ramp, axial(26,32,2.5)).clean()


def switch_case():
    case = box(21.1,33.9,5.8,HEIGHT-5,HEIGHT+1.5)
    for x in AXES:
        case = case.cut(cross(x,HEIGHT,1.05,8))
    return case


def export_part(name, s):
    path = OUT / 'print' / (name+'.step')
    cq.exporters.export(s, str(path))
    t = cq.importers.importStep(str(path)).val()
    assert t.isValid() and len(t.Solids()) == 1 and abs(t.Volume()-s.Volume()) < 0.001, name
    return t


def reference(label, body, piston, plug, case):
    # Spring and lever are schematic. Lever shown at nominal operating position.
    assy = cq.Assembly(name=label)
    wire = cq.Wire.makeHelix(27.4/10,27.4,3.7)
    coil = cq.Workplane('XZ').center(3.7,0).circle(.3).sweep(wire).val()
    coil = coil.rotate((0,0,0),(0,1,0),90).translate((26.3,0,0))
    lever = (cq.Workplane('XZ').polyline([(23,HEIGHT-6.8),(33.6,HEIGHT-5.3),
                (33.6,HEIGHT-5),(23,HEIGHT-6.5)]).close().extrude(1.5,both=True).val())
    grey = (.6,.68,.73)
    for name,part,color in [('housing',body,(.12,.37,.52)),('rod',piston,(.97,.55,.1)),
        ('plug',plug,(.07,.57,.49)),('spring_REF',coil,grey),('switch_REF',case,(.2,.2,.25)),
        ('lever_OP_REF',lever,grey),('M3_REF',cross(77,0,1.5,30),grey),
        ('M2_A_REF',cross(AXES[0],HEIGHT,1,20),grey),('M2_B_REF',cross(AXES[1],HEIGHT,1,20),grey)]:
        assy.add(part,name=name,color=cq.Color(*color))
    target = OUT / (label+'_reference.step')
    assy.export(str(target))
    assert len(cq.importers.importStep(str(target)).val().Solids()) == 9


def main():
    (OUT/'print').mkdir(parents=True,exist_ok=True)
    body = export_part('housing_x2',housing())
    plug = export_part('rear_plug_x2',axial(40,54,2.5).fuse(axial(54,84,7.8)).cut(cross(77,0,1.8,20)))
    shim = export_part('optional_shim_2mm_x2',axial(52,54,7.3).cut(axial(51,55,2.9)))
    case = switch_case()
    def clear(a,b):
        assert a.intersect(b).Volume() < 1e-5
    for a,b in [(body,plug),(body,shim),(shim,plug),(body,case)]:
        clear(a,b)
    for x in AXES:
        for z in (13,HEIGHT,17):
            bolt = cross(x,z,1,20)
            clear(body,bolt)
            clear(case.translate((0,0,z-HEIGHT)),bolt)
    for s in (body,plug):
        clear(s,cross(77,0,1.5,30))
    for label,d in [('V1S',8),('V2S',5)]:
        piston = export_part(f'{label}_rod_D{d}_x1',rod(d))
        for x in range(TRAVEL+1):
            moving = piston.translate((x,0,0))
            for fixed in (body,plug,shim,case):
                clear(moving,fixed)
            for thickness in (0,2):
                envelope = axial(26+x,54-thickness,4).cut(axial(25+x,55,2.8))
                for fixed in (moving,body,plug,case):
                    clear(envelope,fixed)
        assert piston.translate((8.1,0,0)).intersect(plug).Volume() > 1
        reference(label,body,piston,plug,case)
        print(label,'passed',flush=True)
    with zipfile.ZipFile(OUT/'Button_simple_STEP.zip','w',zipfile.ZIP_DEFLATED) as z:
        for p in sorted((OUT/'print').glob('*.step')):
            z.write(p,p.name)
        z.writestr('README.txt','两套试配件，单位 mm，1:1。x2 各打印两件，x1 各一件，共八件，含备用垫片。无需攻丝或车削。请先确认滑动配合、清孔和去支撑能力并报价。')
    with zipfile.ZipFile(OUT/'Button_simple_STEP.zip') as z:
        assert len(z.namelist())==6 and z.testzip() is None


if __name__ == '__main__':
    main()
