"""Convert the parked base geometry from expanded ATOM description to MJCF."""
import xml.etree.ElementTree as ET
import numpy as np
from clearance import link,offset
from scene import vec,look

def mount(doc):
    world=doc.find('worldbody')
    table=world.find('geom')
    table.attrib.update(pos='.715 -.46 -.025',size='.25 .33 .025')
    for x in [.5,.93]:
        for y in [-.76,-.16]:
            ET.SubElement(world,'geom',type='box',pos=vec([x,y,-.5025]),size='.023 .023 .4525',rgba='.45 .53 .61 1')
    top=offset('base_top')/1000
    pedestal=offset('pedestal')/1000+top
    ground=-(pedestal+offset('arm_mount')/1000)
    assert abs(ground[2]+.955)<1e-7
    ET.SubElement(world,'geom',type='plane',pos=vec(ground),size='5 5 .1',rgba='.155 .21 .27 1')
    holder=ET.SubElement(world,'body',name='parked_base',pos=vec(ground),euler='0 0 -1.571')
    for name in ['base_body','left_wheel','right_wheel','arm_pedestal']:
        p=pedestal if name=='arm_pedestal' else offset(name)/1000
        body=ET.SubElement(holder,'body',name=name,pos=vec(p))
        for v in link(name).findall('visual')+link(name).findall('collision'):
            origin=v.find('origin')
            pos='0 0 0' if origin is None else origin.get('xyz')
            geom=v.find('geometry')[0]
            if geom.tag=='box':
                attrs=dict(type='box',size=vec(np.fromstring(geom.get('size'),sep=' ')/2))
            else:
                attrs=dict(type='cylinder',size=vec([geom.get('radius'),float(geom.get('length'))/2]),euler='1.57079633 0 0')
            if v.tag=='visual':
                color=v.find('material/color')
                rgba=color.get('rgba') if color is not None else '.68 .71 .74 1'
                attrs.update(contype='0',conaffinity='0',rgba=rgba)
            else:attrs.update(rgba='0 0 0 0')
            ET.SubElement(body,'geom',pos=pos,**attrs)
    world.append(ET.fromstring(look('parked',[-1.03,-2.83,1.06],[.28,-.18,-.025],39)))
