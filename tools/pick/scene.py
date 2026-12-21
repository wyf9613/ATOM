"""Import the project SDF fixtures and vendor UF850 link frames inside Docker."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import yaml
import mujoco as mj

src = Path('/jazzy_ws/src')
sys.path.insert(0, str(src/'atom_xarm_sim'))
from atom_xarm_sim import camera_experiment as scene

def vec(v):
    return ' '.join(map(str,v))

def look(name, eye, target, fov):
    z = np.subtract(eye,target)
    z /= np.linalg.norm(z)
    x = np.cross([0,0,1], z)
    x /= np.linalg.norm(x)
    return f'<camera name="{name}" pos="{vec(eye)}" xyaxes="{vec(x)} {vec(np.cross(z,x))}" fovy="{fov}"/>'

def fixture(path):
    xml = ''
    root = ET.parse(path)
    for part in root.findall('.//visual'):
        name = part.get('name')
        pos = ' '.join(part.findtext('pose').split()[:3])
        size = np.fromstring(part.findtext('geometry/box/size'),sep=' ')/2
        color = part.findtext('material/diffuse')
        attrs = 'contype="0" conaffinity="0"' if name.startswith('tag_') else ''
        xml += f'<geom name="{name}" type="box" size="{vec(size)}" pos="{pos}" rgba="{color}" {attrs}/>'
    return xml

def tube(path,mu):
    xml = ''
    for part in ET.parse(path).findall('.//collision'):
        name = part.get('name')
        pose = part.findtext('pose').split()
        box = part.findtext('geometry/box/size')
        typ = 'box' if box else 'cylinder'
        size = np.fromstring(box,sep=' ')/2 if box else [0.0068,0.0015]
        xml += f'<geom name="{name}" type="{typ}" size="{vec(size)}" pos="{vec(pose[:3])}" euler="{vec(pose[3:])}" friction="{mu} .0001 .00001" rgba=".09 .77 .94 .83"/>'
    return xml

def model(out,mu=.6,offset=0,empty=False,v2=False,pickup=1,occupied=False):
    desc=src/'xarm_ros2/xarm_description'
    joints=yaml.safe_load((desc/'config/kinematics/default/uf850_default_kinematics.yaml').read_text())['kinematics']
    meshes=arm=''
    for i in range(7):
        name='link'+(str(i) if i else '_base')
        meshes+=f'<mesh name="{name}" file="{desc}/meshes/uf850/visual/{name}.stl"/>'
        if i:
            j=joints[f'joint{i}']
            pos=vec(j[k] for k in ('x','y','z'))
            angles=vec(j[k] for k in ('roll','pitch','yaw'))
            arm+=f'<body name="{name}" pos="{pos}" euler="{angles}"><joint axis="0 0 1" armature="1000"/>'
        color='.12 .25 .39 1' if i in [0,4,6] else '.83 .89 .94 1'
        arm+=f'<geom type="mesh" mesh="{name}" rgba="{color}" contype="0" conaffinity="0"/>'
    jaws=act=''
    for side,s in [('left',1),('right',-1)]:
        jaws+=f"""
        <body name="{side}" pos="0 {s*.028} .138">
          <joint name="{side}" type="slide" axis="0 {-s} 0" damping="7" range="0 .023"/>
          <geom name="{side}_finger" type="box" pos="0 0 -.005" size=".009 .005 .047" rgba=".19 .28 .36 1" mass=".045"/>
          <geom name="{side}_pad" type="box" pos="0 {-s*.002} .062" size=".010 .004 .021" friction="{mu} .0001 .00001" rgba=".98 .52 .08 1" mass=".015"/>
        </body>"""
        act+=f'<position joint="{side}" kp="500" forcerange="-4 4"/>'
    rack=fixture(scene.write_tag_rack(out/'rack.sdf'))
    shelf=fixture(scene.write_two_level_shelf(out/'shelf.sdf'))
    walls=tube(scene.write_transparent_tube(out/'tube.sdf'),mu)
    obj='' if empty else f"""
      <body name="tube" pos=".73 {(-.495 if pickup==1 else -.425)+offset} .1945">
        <freejoint/><inertial pos="0 0 0" mass=".015" diaginertia=".000012 .000012 .000001"/>
        {walls}
        <geom type="cylinder" pos="0 0 .041" size=".0071 .003" rgba="1 .38 .05 1" contype="0" conaffinity="0" mass="0"/>
      </body>"""
    if occupied:
        # A second free body has the same mass, geometry and friction as the payload.
        blocker=ET.fromstring(obj)
        blocker.set('name','resident')
        blocker.set('pos',vec([.73,-.425 if pickup==1 else -.495,.1945]))
        for geom in blocker.findall('geom[@name]'):
            geom.set('name','resident_'+geom.get('name'))
        obj+=ET.tostring(blocker,encoding='unicode')
    xml=f"""<mujoco>
    <compiler angle="radian" eulerseq="XYZ"/>
    <option timestep=".001" cone="elliptic" impratio="10" iterations="50" gravity="0 0 -9.81"/>
    <visual><global offwidth="960" offheight="720"/><quality shadowsize="1024" offsamples="2"/>
    <headlight ambient=".5 .5 .5" diffuse=".5 .5 .5" specular=".1 .1 .1"/><map znear=".003"/></visual>
    <default><geom solref=".004 1" solimp=".95 .99 .001" friction=".6 .0001 .00001"/></default>
    <asset>{meshes}<texture name="grid" type="2d" builtin="checker" rgb1=".24 .31 .37" rgb2=".27 .34 .40" width="256" height="256"/>
    <material name="mat" texture="grid" texrepeat="7 6"/></asset>
    <worldbody>
      <light pos=".2 -1 2" dir="0 .3 -1" directional="true"/>
      {look('global',[-.28,-1.92,1.04],[.34,-.23,.34],34)}
      {look('close',[.515,-.845,.39],[.721,-.46,.219],30)}
      <geom type="box" size=".9 .75 .025" pos=".32 -.2 -.025" material="mat"/>
      <body pos=".7 -.46 0">{shelf}</body><body name="rack" mocap="true" pos=".7 -.46 .138">{rack}</body>
      <body name="base" euler="0 0 -1.571">{arm}
        <site name="tcp" pos="0 0 .2" size=".0001" rgba="0 0 0 0"/>
        <camera name="wrist" pos="-.08 0 .06" xyaxes="0 1 0 1 0 0" fovy="46.826"/>
        <geom name="camera" type="box" pos="-.08 0 .043" size=".014 .029 .016" rgba=".07 .12 .18 1"/>
        <geom name="housing" type="box" pos="0 0 .042" size=".035 .044 .046" rgba=".22 .34 .45 1"/>
        <geom name="bracket" type="box" pos="-.05 0 .035" size=".017 .015 .006" rgba=".4 .5 .6 1"/>
        {jaws}
      {'</body>'*7}
      {obj}
    </worldbody><actuator>{act}</actuator></mujoco>"""
    if v2:
        from v2_tool import install
        xml=install(xml,mu)
    (out/'scene.xml').write_text(xml)
    return mj.MjModel.from_xml_string(xml)
