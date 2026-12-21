"""1 ms contact experiment. Only arm joint coordinates are prescribed."""
from pathlib import Path
import json,sys,csv,os
from handoff import front_position
import numpy as np
import mujoco as mj
from scene import model,scene
from solve import ik
from vision import snapshot

class Stop(Exception): pass

def run(out,case):
    out.mkdir(parents=True)
    if case not in ('nominal','empty','slick','bias','stale','plus1','minus1','missing','shift','occluded','place_stale','late_shift','late_hidden','drift','blind_shift','high_support','angle_error','translation_error'):
        raise ValueError(case)
    v2=os.environ.get('ATOM_TOOL')=='v2'
    if v2:
        from v2_tool import orientation,q0,limits,gap0
    else:
        orientation=None
        q0=[.45,-.85,-1.12,-1.13,1.46,.24]
        gap0=.044
    squeeze=.0145 if v2 else .019
    pickup=int(os.environ.get('PICK_FROM','1'))
    if pickup not in (1,2):raise ValueError('Expected source 1 or 2')
    drop=3-pickup
    direction=drop-pickup
    empty=case=='empty'
    m=model(out,mu=.005 if case=='slick' else .6,offset={"plus1":.001,"minus1":-.001}.get(case,0),empty=empty,v2=v2,pickup=pickup)
    d=mj.MjData(m)
    d.qpos[:6]=q0
    source=os.environ.get('APPROACH_RUN')
    if source and pickup!=1:raise ValueError('G1 report must be for slot 1')
    start=front_position(source) if source else np.array([.5305,-.495,.247])
    if v2:
        if source:raise ValueError('G1 report uses a different tool and camera mount')
        # Match the proxy's nominal camera pose, not its TCP. The V2
        # lens is closer to the fingers and needs room for adjacent IDs.
        start=np.array([.43845,-.495,.240475])
    if pickup==2:
        # Coarse start only. The command still needs the actual source image.
        start[1]=-.425
    initial=start.tolist()
    q=ik(m,d,start,orientation)
    # Both tools look along +X. Keep the nominal mount fixed. Point
    # the optical axis at the tag, even when the TCP is off that axis.
    mj.mj_forward(m,d)
    camera_offset=d.camera('wrist').xpos.copy()-d.site('tcp').xpos
    if not np.allclose(-d.camera('wrist').xmat.reshape(3,3)[:,2],[1,0,0],atol=1e-6):
        raise ValueError('wrist optical axis must be horizontal and forward')
    rows=[]; frames=[]; events=[]; images=[]; rack_frames=[]
    rack0=d.mocap_pos[0].copy()
    def read(label,target):
        try:goal,stamp=snapshot(m,d,out,label,target,images,case,camera_offset)
        except ValueError as e:raise Stop(str(e))
        if case=='place_stale' and label=='reacquire':
            segment('Wait',start,squeeze,1100,True)
        if not 0<=d.time-stamp<=1:raise Stop('expired '+label)
        images[-1]['center_error_px']=(np.mean(images[-1]['corner_px'],axis=0)-[319.5,239.5]).tolist()
        return goal
    def hide():
        for i in range(m.ngeom):
            if m.geom(i).name.startswith(f'tag_{drop}_'):m.geom_rgba[i,3]=0
    names=[m.geom(i).name for i in range(m.ngeom)]
    def segment(label,goal,close,ms,held=False):
        nonlocal q,start
        events.append((label,round(d.time,4)))
        qs=[q]
        for u in np.linspace(0,1,ms//10+1)[1:]:
            qs.append(ik(m,d,start+(goal-start)*u**3*(10-15*u+6*u*u),orientation))
        qs=np.array(qs)
        if v2 and (np.any(qs<limits[:,0]) or np.any(qs>limits[:,1]) or np.max(np.abs(np.diff(qs,axis=0)))>.0314):
            raise Stop('arm limit exceeded')
        init=d.ctrl[0]
        # Fixture disturbance is applied by the test environment, never read by the pose solver.
        delta=0
        if label=='Retreat' and case=='shift':delta=.012
        if label=='Line up' and case=='late_shift':delta=-.004
        if label=='Line up' and case=='drift':delta=.015
        if label=='Reapproach' and case=='blind_shift':delta=.009
        for k in range(ms):
            if delta:
                u=np.clip((k-ms*.55)/(.35*ms),0,1)
                d.mocap_pos[0,1]=rack0[1]+delta*u*u*(3-2*u)
            a,b=qs[k//10:k//10+2]
            d.qpos[:6]=a+(b-a)*(k%10)/10
            d.qvel[:6]=(b-a)*100
            d.ctrl[:]=init+(close-init)*min(1,(k+1)/(600 if v2 else 400))
            mj.mj_step(m,d)
            pads=set(); support=False; bad=[]; guide_hit=False
            for c in d.contact:
                pair=[names[g] for g in c.geom]
                is_tube=any(n.startswith(('wall_','sealed_')) for n in pair)
                if is_tube and any(n.startswith('resident_') for n in pair):
                    bad.append(pair)
                if is_tube:
                    pads.update(n for n in pair if n.endswith('_pad'))
                    support |= 'rack_body' in pair
                    guide_hit |= any(n.startswith('slot_') for n in pair)
                if not is_tube and any(n.endswith(('_finger','_pad')) or n in ('camera','housing','bracket','gripper_base','camera_bracket','esp32_bracket','flange_adapter','d435i_body') for n in pair):
                    bad.append(pair)
            tip=d.site('tcp').xpos
            p=d.body('tube').xpos if not empty else np.zeros(3)
            gap=gap0-d.qpos[6:8].sum()
            tilt=np.arccos(np.clip(d.body('tube').xmat[8],-1,1)) if not empty else 0
            rows.append([d.time-.001,label,*tip,*p,gap,len(pads),int(support),tilt,len(bad),int(guide_hit)])
            if (len(rows)-1)%40==0:
                frames.append(d.qpos.copy())
                rack_frames.append(d.mocap_pos[0].copy())
            if guide_hit:raise Stop('unexpected guide contact')
            if bad:raise Stop('unintended contact '+str(bad[0]))
            # End downward travel when the tube bottom first meets the support,
            # never force through the seat to reach a commanded Z value.
            if label=='Lower' and support:
                # Compare with the estimated touchdown plane, not a virtual
                # travel limit below the shelf. Normal runs have no overtravel.
                if abs(goal[2]-tip[2])>.002:raise Stop('premature support')
                start=tip.copy()
                q=a+(b-a)*(k%10)/10
                d.qpos[:6]=q
                return
            if held and (len(pads)!=2 or abs(p[2]-tip[2]-baseline)>.002 or tilt>.05):
                raise Stop('grasp lost or excessive slip/tilt')
        start=goal
        q=qs[-1]
        print(label, np.round(rows[-1][2:],6),flush=True)
    result='PASS'
    try:
        segment('Observe',start,0,500)
        mj.mj_forward(m,d)
        stamp=d.time
        if case=='missing':raise Stop('no observation')
        pick=read('pick',pickup)
        if case=='stale':segment('Delay',start,0,1100)
        if not 0<=d.time-stamp<=1:
            raise Stop('stale or invalid observation')
        if case=='bias':pick[1]+=.009
        if abs(pick[1]-start[1])>.006:
            raise Stop('lateral correction exceeds 6 mm test limit')
        segment('Align',np.array([start[0],pick[1],pick[2]]),0,700)
        # Refresh the same Tag at alignment, then freeze the remaining
        # feed. No further image can steer this straight segment.
        aligned=read('aligned',pickup)
        pick=np.array([aligned[0],start[1],start[2]])
        segment('Approach',pick,0,3000 if v2 else 2000)
        segment('Close',pick,squeeze,700)
        if any(r[9]!=2 or not .012<r[8]<.015 for r in rows[-100:]):
            raise Stop('unconfirmed grasp')
        baseline=rows[-1][7]-rows[-1][4]
        segment('Test lift',pick+[0,0,.012],squeeze,550,True)
        segment('Lift',pick+[0,0,.085],squeeze,950,True)
        segment('Hold',start,squeeze,900,True)
        if min(r[7]-.0475-.190 for r in rows[-900:])<.02:raise Stop('insufficient clearance')
        segment('Retreat',start-[.210,0,0],squeeze,1850,True)
        if case=='occluded':hide()
        segment(f'Find Tag {drop}',start,squeeze,650,True)
        dest=read('reacquire',drop)
        if np.linalg.norm(dest[:2]-start[:2])>.275:raise Stop('target out of range')
        stand_off=.165
        segment('Line up',dest+[-stand_off,0,.085],squeeze,1250,True)
        if case=='late_hidden':hide()
        segment(f'Check Tag {drop}',start,squeeze,600,True)
        refined=read('confirm',drop)
        if np.linalg.norm(refined-dest)>.006:raise Stop('target moved beyond correction limit')
        dest=refined
        segment('Correct',dest+[-stand_off,0,.085],squeeze,450,True)
        segment('Reapproach',dest+[0,0,.085],squeeze,1600,True)
        # Inject a 5 mm downwards calibration error only for the guard test.
        landing=dest.copy()
        if case=='high_support':landing[2]-=.005
        segment('Lower',landing,squeeze,1450,True)
        if not rows[-1][10]:raise Stop('no landing support')
        segment('Seat check',start,squeeze,120)
        if not all(r[10] for r in rows[-50:]):raise Stop('support lost')
        segment('Release',start,0,700)
        segment('Retract',start-[.2,0,0],0,1700)
        segment('Verify',start,0,650)
        if any(not r[10] or r[9] or np.linalg.norm(np.array(r[5:7])-(d.mocap_pos[0,:2]+[.030,scene.SLOT_Y_M[drop]]))>.002 or r[11]>.05 for r in rows[-500:]):
            raise Stop('not seated')
    except Stop as e:
        result=str(e)
    with (out/'trace.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow('t_s phase tcp_x tcp_y tcp_z tube_x tube_y tube_z gap_m pad_count supported tilt_rad unintended guide_hit'.split())
        w.writerows(rows)
    np.save(out/'frames.npy',frames)
    np.save(out/'rack.npy',rack_frames)
    report=dict(pickup=pickup,drop=drop,mode="horizontal_tag",camera_offset_m=camera_offset.tolist(),parked=os.environ.get('PARKED')=='1' and v2,tool='v2' if v2 else 'proxy',vision=images,rack_m=d.mocap_pos[0].tolist(),case=case,result=result,events=events,approach=source,front_m=initial)
    lifted=[r for r in rows if r[1] in ('Test lift','Lift','Hold','Retreat',f'Find Tag {drop}','Line up',f'Check Tag {drop}','Correct','Reapproach','Lower')]
    hold=[r for r in rows if r[1]=='Hold']
    if hold:
        report.update(min_hold_clearance_mm=1000*min(r[7]-.0475-.190 for r in hold),
                      max_vertical_slip_mm=1000*max(abs(r[7]-r[4]-baseline) for r in lifted),
                      max_tilt_deg=np.degrees(max(r[11] for r in lifted)),
                      final_xy_error_mm=1000*np.linalg.norm(np.array(rows[-1][5:7])-(d.mocap_pos[0,:2]+[.030,scene.SLOT_Y_M[drop]])) if result=='PASS' else None)
    (out/'report.json').write_text(json.dumps(report,indent=2))
    print(report)
    return result

if __name__=='__main__':
    expected={'nominal':'PASS','empty':'unconfirmed grasp','slick':'grasp lost',
              'bias':'lateral correction','stale':'stale','missing':'no observation','shift':'PASS','late_shift':'PASS',
              'occluded':'no valid target','late_hidden':'no valid target',
              'drift':'target moved','place_stale':'expired','blind_shift':'unexpected guide contact','high_support':'premature support','angle_error':'unexpected guide','translation_error':'unexpected guide'}
    failed=[]
    for case in sys.argv[2:]:
        result=run(Path(sys.argv[1])/case,case)
        if case in expected and not result.startswith(expected[case]):failed.append(case)
    if failed:sys.exit(f'Unexpected outcomes: {failed}')
