"""Read-only horizontal tool / rack cross-section review. All coordinates in mm.

No physics engine. Nominal full travel along the front normal. The lens is
assumed at the centre of the housing face. The STL check is separate from
the camera housing calculation. Camera shifts never translate the clamp.
"""
from pathlib import Path
from math import tan
import hashlib
import json
import subprocess
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'output/horizontal_review'
MESH=ROOT/'tmp/pick/assets/generated'
MECH='78778117a79541afc780145c9fd0c9cf6bdb373c'
SIM='156d28bee7701928371d0beb26b4f732d026fce4'
PKG='ros2_ws/src/atom_gripper_description/'
SIM_PKG='ros2_ws/src/atom_xarm_sim/atom_xarm_sim/'
SECTION=210.0  # candidate section 10 mm behind finger tips, not URDF TCP

def source(rev,path):
    return subprocess.check_output(['git','show',f'{rev}:{path}'],cwd=ROOT).decode()

def models():
    urdf=ET.fromstring(source(MECH,PKG+'urdf/atom_mount_v2.urdf.xacro'))
    body=urdf.find(".//link[@name='${prefix}d435i_body']")
    joint=urdf.find(".//joint[@name='${prefix}d435i_body_joint']")
    mount=ET.fromstring(source(MECH,PKG+'urdf/atom_gripper_v2.urdf.xacro'))
    shift=float(mount.find('.//origin[@xyz]').get('xyz').split()[-1])*1000
    mm=lambda s: np.fromstring(s,sep=' ')*1000
    origin=mm(joint.find('origin').get('xyz'))+[0,0,shift]
    size=mm(body.find('visual/geometry/box').get('size'))
    padded=mm(body.find('collision/geometry/box').get('size'))
    assert np.allclose(origin,[0,-73,149.525])
    # Local coordinates for review are (lateral, above optical axis, forward
    # of flange). Gripper +Z is horizontal and +Y points upward.
    meshes={}
    for name in ['base','left_finger','right_finger','mount/camera_bracket','mount/flange_adapter']:
        filename=name+'.stl'
        data=(MESH/filename).read_bytes()
        pointer=source(MECH,PKG+'meshes/generated/'+filename)
        if 'oid sha256:'+hashlib.sha256(data).hexdigest() not in pointer:
            raise ValueError('Review mesh does not match pinned Git LFS object: '+filename)
        v=np.frombuffer(data,dtype='(12,)f4,u2',offset=84)['f0'][:,3:].reshape(-1,3,3).astype(float)
        meshes[name.split('/')[-1]]=np.stack([v[:,:,1]-43.494,-v[:,:,2]-22.225-origin[1],
                                              80.8-v[:,:,0]],axis=-1)
    return origin,size,padded,meshes

def racks():
    # Original Gazebo model, using the printed marker plane and the
    # collision rail as separate references. Assert the source dimensions.
    sdf=source(SIM,SIM_PKG+'camera_experiment.py')
    geometry=source(SIM,SIM_PKG+'geometry.py')
    for s in ['TAG_LOCAL_X_M = -0.0695','TAG_LOCAL_Z_M = 0.029']:
        assert s in geometry
    assert "ET.SubElement(camera, 'horizontal_fov').text = '1.0472'" in sdf
    assert "ET.SubElement(clip, 'near').text = '0.08'" in sdf
    for s in ["'0.006 0.31 0.055', '-0.065 0 0.028", "0.030 {yy:.6f} 0.048",
              '0.028 0.004 0.008','0.125 0.31 0.018','0.0034 0.0011 0.092']:
        assert s in sdf
    yield dict(name='gazebo4',ids=[0,1,2,3],pitch=70.,depth=99.5,rail_start=1.5,
               rail_thick=6.,rail_top=26.5,rail_bottom=-28.5,seat=-20.,guide_front=85.5,
               guide_end=113.5,guide_top=23.,guide_thick=8.,tube_top=75.,diameter=14.,
               opening=20.,end_wall=None)
    design=json.loads(source(MECH,'hardware/试管架/v1/geometry_checks.json'))
    p=design['parameters']
    assert p==json.loads(source(MECH,'hardware/试管架/v1/parameters.json'))
    for name in ('small','large'):
        v=design['variants'][name]
        settings=p['variants'][name]
        depth=p['slot_y']-p['front_y']
        height=v['vessel_seat_z']/2
        ids=settings['tag_ids']
        for i,row in enumerate(v['slots']):
            assert row['tag_id']==ids[i] and row['slot']==i+1
            assert row['tag_to_seat_translation_rack_axes_mm']==[0,depth,height]
        guide=height+settings['guide_above_seat']+p['thickness']
        yield dict(name=name,ids=ids,pitch=p['slot_x'][1]-p['slot_x'][0],depth=depth,
                   rail_start=0.,rail_thick=p['thickness'],rail_bottom=-height,rail_top=height,
                   seat=height,guide_front=p['thickness'],guide_end=p['depth']-2*p['front_y']-p['thickness'],
                   guide_top=guide,guide_thick=p['thickness'],tube_top=height+settings['vessel_height'],
                   diameter=settings['vessel_diameter'],opening=v['hole_diameter'],
                   end_wall=p['slot_x'][0]-p['thickness'])

def strip(mesh,axis,lo,hi):
    """Get extreme candidates for triangles clipped to a slab, including cut edges."""
    pts=mesh.reshape(-1,3)
    a=pts
    b=np.roll(mesh,-1,axis=1).reshape(-1,3)
    out=[a[(a[:,axis]>=lo)&(a[:,axis]<=hi)]]
    for value in (lo,hi):
        mask=(a[:,axis]<value)!=(b[:,axis]<value)
        u,w=a[mask],b[mask]
        out.append(u+(w-u)*((value-u[:,axis])/(w[:,axis]-u[:,axis]))[:,None])
    return np.vstack(out)

def evaluate():
    centre,size,padded,meshes=models()
    housing=centre[2]+size[2]/2
    envelope=centre[2]+padded[2]/2
    fingers=np.concatenate([meshes[x+'_finger'] for x in ('left','right')])
    section=strip(fingers,2,SECTION-.001,SECTION+.001)
    # Jaw closing midpoint at the candidate longitudinal station.
    left=strip(meshes['left_finger'],2,SECTION,SECTION)
    right=strip(meshes['right_finger'],2,SECTION,SECTION)
    pinch=(left[:,0].min()+right[:,0].max())/2
    open_gap=left[:,0].min()-right[:,0].max()
    result=dict(jaw_midpoint_x=pinch,nominal_gap=open_gap,units='mm',sim_source=SIM,mechanical_source=MECH,hardware_samples=0,
                camera_face=housing,collision_face=envelope,grip_section=SECTION,
                tip=float(fingers[:,:,2].max()),section_z=[section[:,1].min(),section[:,1].max()],
                cases={})
    for rack in racks():
        name=rack['name']
        d=rack['depth']
        # Frontoparallel pinhole bounds, not detector success distances.
        view=dict(near_clip=80.,centered_target_and_neighbor_min=(rack['pitch']+20)/tan(1.0472/2),
                  centered_full_array_min=((len(rack['ids'])-1)*rack['pitch']/2+20)/tan(1.0472/2),
                  remaining_from_lens_240=240+d-(SECTION-housing))
        # A positive value separates the component from the plane before contact.
        shifts={}
        for retreat in (0,10,20,40,50,55,60,65):
            shifts[str(retreat)]=dict(face_to_tag=SECTION-housing-d+retreat,
                                      box_to_tag=SECTION-envelope-d+retreat,
                                      box_to_rail=SECTION-envelope-d+retreat+rack['rail_start'])
        # The central slots span all listed meshes laterally. Only rearward
        # travel of the camera housing is varied. The V3 STL is unmodified.
        rail={}
        for part,mesh in meshes.items():
            hits=strip(mesh,1,rack['rail_bottom'],rack['rail_top'])
            if len(hits):
                z=hits[:,2].max()
                rail[part]=SECTION-z-d+rack['rail_start']
        band=strip(fingers,2,SECTION-d+rack['guide_front'],SECTION-d+rack['guide_end'])
        gap=band[:,1].min()-rack['guide_top']
        # Intersect the actual open-finger triangles with the plate's
        # mid-plane. Select a point in solid material between the holes.
        witness=None
        ends=[]
        if name!='gazebo4':
            h=rack['guide_top']-rack['guide_thick']/2
            points=strip(fingers,1,h,h)
            forward=points[:,2]+d-SECTION
            inside=(forward>rack['guide_front']) & (forward<rack['guide_end'])
            inside &= (np.abs(points[:,0])>rack['opening']/2) & (np.abs(points[:,0])<rack['pitch']/2)
            if inside.any():
                u,y,z=points[inside][0]
                witness=[u,y,z+d-SECTION]
            # At either outer position the first 22 mm of end panel has
            # no shelf tab cuts before 22 mm (exclude front apron slot).
            for sign in [-1,1]:
                side=sign*(rack['end_wall']+1.5)
                pts=strip(fingers,0,side,side)
                depth=pts[:,2]+d-SECTION+6
                mask=(depth>0)&(depth<21.8)&(pts[:,1]>40)&(pts[:,1]<rack['guide_top']+8)
                if mask.any():
                    hit=pts[mask][np.argmax(pts[mask,2])]
                    ends.append([side,hit[1],hit[2]+d-SECTION+6])
        # A tip can pass the plate during horizontal feed before reaching
        # the vessel. Include the entire swept range in the lower bound.
        sweep=strip(fingers,2,SECTION-d+rack['guide_front'],1e4)
        overlaps=max(0.,min(section[:,1].max(),rack['tube_top'])-
                     max(section[:,1].min(),rack['guide_top']))
        # Concept-only offsets, changing the camera rather than the wrist
        # pitch. Re-centering the tag raises the jaws by the same amount
        # as lowering the camera relative to the gripper.
        drops={}
        for down in (0,10,12,15,18):
            drops[str(down)]=dict(finger_to_guide=sweep[:,1].min()+down-rack['guide_top'],
                lower_tip_below_vessel_top=rack['tube_top']-sweep[:,1].min()-down)
        # Candidate aperture for the SMALL end slots only, assuming a
        # separately calibrated optical centre aligned with the jaw midline.
        edge_trial=None
        if name=='small':
            tip=strip(fingers,2,SECTION-d-6,1e4)
            travel=9.
            edge_trial=dict(inward_each=travel,gap=open_gap-2*travel,
                            radial_entry_margin=(open_gap-2*travel-rack['diameter'])/2,
                            outside_to_end=rack['end_wall']-(max(abs(tip[:,0]-pinch))-travel))
        result['cases'][name]=dict(rack=rack,ideal_camera=view,retreat=shifts,rail_clearance=rail,
                camera_drop_sensitivity=drops,centered_edge_trial=edge_trial,
                finger_lowest_swept=sweep[:,1].min(),finger_to_guide_projection=gap,
                guide_point_x_height_depth=witness,end_points_x_height_from_outer_edge=ends,section_exposed_overlap=overlaps,
                minimum_lift_level_with_guide=rack['guide_top']-rack['seat'])
    return result

if __name__=='__main__':
    OUT.mkdir(exist_ok=True,parents=True)
    r=evaluate()
    (OUT/'geometry.json').write_text(json.dumps(r,indent=2,default=float)+'\n')
    print(r['section_z'])
    for n,c in r['cases'].items():
        print(n,c['rail_clearance'],c['finger_to_guide_projection'],c['guide_point_x_height_depth'], c['end_points_x_height_from_outer_edge'],
              c['section_exposed_overlap'],c['retreat']['0'])
