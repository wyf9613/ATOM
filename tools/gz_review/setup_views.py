"""Container-only launch overlay. Two fixed, passive RGB sensors."""
from pathlib import Path
import sys
import math
import json
import xml.etree.ElementTree as ET

def attach(path):
    tree=ET.parse(path)
    world=tree.getroot().find('world')
    views={
        'global':([-.97,-2.25,2.03],[.11,-.79,1.36],512,384,.93),
        'detail':([.06,-1.72,1.57],[.37,-1.00,1.225],320,240,.85),
    }
    for name,(eye,aim,w,h,fov) in views.items():
        dx,dy,dz=[b-a for a,b in zip(eye,aim)]
        pose=eye+[0,-math.atan2(dz,math.hypot(dx,dy)),math.atan2(dy,dx)]
        model=ET.SubElement(world,'model',name='review_'+name)
        ET.SubElement(model,'static').text='true'
        ET.SubElement(model,'pose').text=' '.join(map(str,pose))
        link=ET.SubElement(model,'link',name='observer')
        sensor=ET.SubElement(link,'sensor',type='camera',name='review_'+name)
        for k,v in [('topic','/review/'+name),('always_on','true'),('update_rate','10')]:
            ET.SubElement(sensor,k).text=v
        cam=ET.SubElement(sensor,'camera')
        ET.SubElement(cam,'horizontal_fov').text=str(fov)
        image=ET.SubElement(cam,'image')
        for k,v in [('width',w),('height',h),('format','R8G8B8')]:
            ET.SubElement(image,k).text=str(v)
        clip=ET.SubElement(cam,'clip')
        ET.SubElement(clip,'near').text='0.03'
        ET.SubElement(clip,'far').text='8'
    tree.write(path,encoding='unicode')
    tree.write('/out/review_world.sdf',encoding='unicode')
    Path('/out/views.json').write_text(json.dumps(views,indent=2))

if __name__=='__main__':
    script=Path(sys.argv[1])
    src=script.read_text()
    for old,new in [
        ('-s -r -v 3','-s -r --headless-rendering -v 3'),
        ('        rack_path = str(write_tag_rack',"""        import runpy
        runpy.run_path('/review/setup_views.py')['attach'](world)
        rack_path = str(write_tag_rack"""),
]:
        assert src.count(old)==1,old
        src=src.replace(old,new)
    compile(src,str(script),'exec')
    script.write_text(src)
