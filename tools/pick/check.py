"""Audit saved traces with the standard library. No simulation dependencies."""
import csv
import json
import sys
from pathlib import Path
from math import isfinite,dist

NEGATIVE={
    'occupied':('Reject occupied','slot occupied'),
    'inspection_blind':('Reject unknown','slot unknown'),
    'inspection_stale':('Reject expired','slot expired'),
    'empty':('Close','unconfirmed grasp'),
    'stale':('Delay','stale or invalid'),
    'missing':('Observe','no observation'),
    'slick':('Test lift','grasp lost'),
    'bias':('Observe','lateral correction'),
    'occluded':('Find Tag 2','no valid target: reacquire'),
    'late_hidden':('Check Tag 2','no valid target: confirm'),
    'place_stale':('Wait','expired reacquire'),
    'drift':('Check Tag 2','target moved beyond'),
    'angle_error':('Close','unexpected guide'),
    'translation_error':('Close','unexpected guide'),
    'high_support':('Lower','premature support'),
    'blind_shift':('Lower','unexpected guide contact'),
}

def verify(root):
    data=json.loads((root/'report.json').read_text())
    with (root/'trace.csv').open() as f:
        rows=list(csv.DictReader(f))
    assert all(isfinite(float(v)) for r in rows for k,v in r.items() if k!='phase')
    assert all(abs(i*.001-float(r['t_s']))<1e-7 for i,r in enumerate(rows))
    assert all(int(r['unintended'])==0 for r in rows)
    pickup=data.get("pickup",1)
    drop=data.get("drop",2)
    phases=list(dict.fromkeys(r['phase'] for r in rows))
    assert phases==[e[0] for e in data['events']]
    level=data.get('mode')=='horizontal_tag'
    if level:
        assert not data.get('guide') and not data.get('inspection')
        assert not {'Guide check','Inspect slot','Inspect hold'} & set(phases)
        if 'Approach' in phases:
            feed=[r for r in rows if r['phase']=='Approach']
            assert [v['label'] for v in data['vision'][:2]]==['pick','aligned']
            fix=data['vision'][1]
            assert fix['valid'] and fix['target']==pickup and pickup in fix['ids']
            assert abs(fix['stamp_s']-float(feed[0]['t_s']))<.0011
            for axis in ('tcp_y','tcp_z'):
                values=[float(r[axis]) for r in feed]
                assert max(values)-min(values)<.00001
    inspection=data.get('inspection')
    if 'inspection' in data and data.get('tool')=='v2' and 'Reapproach' in phases:
        assert inspection is not None
    if inspection:
        stamps=dict(data['events'])
        assert data['tool']=='v2' and 'Correct' not in stamps
        assert phases[7:13]==['Retreat',f'Find Tag {drop}','Line up',f'Check Tag {drop}',
                              'Inspect slot','Inspect hold']
        assert len(data['vision'])==3
        for frame,target,label in zip(data['vision'],[pickup,drop,drop],['Align','Line up','Inspect slot']):
            assert frame['valid'] and frame['target']==target and target in frame['ids']
            assert abs(frame['stamp_s']-stamps[label])<.0011
        assert abs(inspection['stamp_s']-stamps['Inspect hold']-.2)<.0011
        assert (root/'inspection.png').is_file() and (root/'inspection_check.png').is_file()
        if data['case'] in ('occupied','inspection_blind','inspection_stale'):
            assert not {'Reapproach','Guide check','Lower','Release'} & set(phases)
            assert all(r['guide_hit']=='0' for r in rows)
            assert inspection['status']=={'occupied':'occupied','inspection_blind':'unknown',
                                          'inspection_stale':'clear'}[data['case']]
            delay=stamps[phases[-1]]-inspection['stamp_s']
            assert abs(delay-(1.1 if data['case']=='inspection_stale' else 0))<.0011
            assert len([r for r in rows if r['phase']==phases[-1]])==1200
            assert data['max_vertical_slip_mm']<=2
            for r in rows:
                if float(r['t_s'])>=stamps['Inspect slot']:
                    assert int(r['pad_count'])==2 and not int(r['supported'])
                    assert float(r['tube_z'])-.0475>.242
        else:
            assert inspection['status']=='clear' and inspection['outline']['aligned']
            assert abs(stamps['Reapproach']-inspection['stamp_s'])<.0011
    if data['case'] in NEGATIVE:
        phase,why=NEGATIVE[data['case']]
        if data.get('guide') is not None and data['case']=='blind_shift':
            assert not data['guide']['aligned'] and 'Lower' not in phases
            phase,why='Guide check','guide not aligned'
        phase=phase.replace('Tag 2',f'Tag {drop}')
        assert data['result'].startswith(why) and 'Release' not in phases
        assert phases[-1]==phase
        if data['case'] in ('occluded','late_hidden'):
            assert drop not in data['vision'][-1]['ids']
    else:
        assert data['result']=='PASS'
        assert all(r.get('guide_hit','0')=='0' for r in rows)
        first=['Observe','Align','Approach','Close','Test lift','Lift','Hold']
        v2=data.get('tool')=='v2'
        last=['Release']+(['Clear'] if v2 and not level else [])+['Retract','Verify']
        if 'vision' in data:
            middle=['Retreat',f'Find Tag {drop}','Line up',f'Check Tag {drop}','Correct','Reapproach','Lower','Seat check']
            stamps=dict(data['events'])
            if data.get('guide') is not None:
                assert data['guide']['aligned']
                assert abs(data['guide']['stamp_s']-stamps['Lower'])<.002
                middle.insert(middle.index('Lower'),'Guide check')
            assert len(data['vision'])==(4 if level else 3)
            if inspection:
                middle[middle.index('Correct'):middle.index('Reapproach')]=['Inspect slot','Inspect hold']
            fixes=[data['vision'][0],*data['vision'][-2:]]
            for frame,expected,label in zip(fixes,[pickup,drop,drop],['Align','Line up','Inspect slot' if inspection else 'Correct']):
                assert frame['valid'] and frame['target']==expected and expected in frame['ids']
                assert abs(frame['stamp_s']-stamps[label])<.0011
            assert all(r['supported']=='1' for r in [x for x in rows if x['phase']=='Seat check'][-50:])
            retreat=[r for r in rows if r['phase']=='Retreat']
            assert float(retreat[0]['tcp_x'])-float(retreat[-1]['tcp_x'])>(.164 if v2 else .209)
            assert abs(float(retreat[0]['tcp_y'])-float(retreat[-1]['tcp_y']))<.0001
            y=data['rack_m'][1]+(.035 if drop==2 else -.035)
            refined=data['vision'][-1]['goal_m']
            assert abs(refined[1]+(data['camera_offset_m'][1] if level else 0)-y)<.001
            landing=next(r for r in rows if r['phase']=='Lower')
            assert dist([float(landing['tcp_x']),float(landing['tcp_y'])],refined[:2])<.0001
        else:
            middle=['Transfer','Lower']
            y=-.425
        assert phases==first+middle+last
        hold=[r for r in rows if r['phase']=='Hold']
        assert len(hold)==900
        assert all(float(r['tube_z'])-.0475-.190>.020 and not int(r['supported']) for r in hold)
        carry=[r for r in rows if r['phase'] in first[4:]+middle and r['phase']!='Seat check']
        assert all(int(r['pad_count'])==2 and float(r['tilt_rad'])<=.05 for r in carry)
        assert data['max_vertical_slip_mm']<=2
        for r in rows[-500:]:
            assert int(r['supported']) and not int(r['pad_count'])
            assert (float(r['tube_x'])-.73)**2+(float(r['tube_y'])-y)**2<=.002**2
    print(root,data['result'])
    return data

if __name__=='__main__':
    if not __debug__:raise RuntimeError('Run without Python optimization')
    for path in sys.argv[1:]:verify(Path(path))
