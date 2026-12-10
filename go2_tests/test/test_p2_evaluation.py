"""P2 acceptance regressions: fabricated geometry is labeled UNIT TEST, not course evidence."""
import json
import math
import pytest
from go2_tests.p2_evaluation import evaluate, main, project_board, dump_run, contact_metrics, contact_channels

EX = (0,0,0,.5,-.5,.5,.5)  # base forward -> optical z; left -> -optical x
K = (200,0,160,0,200,120,0,0,1)
CAM = dict(k=K,width=320,height=240,optical_from_base=EX)
POSE = (3,0,0,0,0,0,1)


def sample(mode='person', scenario='straight', hidden=False):
    meta=dict(scenario=scenario,light='fixture',reference=2.,start=1.,duration=1.,target_mode=mode)
    events=[]
    for i in range(21):
        t=1+i*.05
        pose=POSE if not (hidden and i>=10) else (3,0,30,0,0,0,1)
        truth=project_board(pose,EX,K,320,240,mode)
        for kind,fields in [
                ('camera',CAM),('pose',{'tf':pose}),('state',{'state':'FOLLOW'}),
                ('cmd',{'vx':0.,'wz':0.}),('safety',{'estop':False}),
                ('odom',{'x':i*.01,'y':0.}),('phase',{'phase':'moving'}),
                ('optical',{'depth':truth['truth_z_m']+.1}),
                ('target',{'valid':truth['expected'] is True,'distance':3.,'box':truth['truth_box']})]:
            events.append(dict(kind=kind,t=t,**fields))
    return events,meta


def test_board_exact_corners_positive_and_hidden():
    r=project_board(POSE,EX,K,320,240)
    assert r['expected'] is True and r['truth_z_m']==pytest.approx(2.99)
    assert r['truth_box'][2]-r['truth_box'][0]==pytest.approx(200*.5/2.99)
    assert project_board((3,0,30,0,0,0,1),EX,K,320,240)['expected'] is False


def test_person_torso_proxy_not_silhouette_iou():
    events,meta=sample()
    for e in events:
        if e['kind']=='target': e['box']=[130,55,190,110]  # contains torso but not envelope
    s,r=evaluate(events,**meta)
    assert s['tp']==21 and s['fp']==s['fn']==0
    assert s['negative_false_alarm_rate'] is None and s['evidence_complete']
    assert all(row['bbox_iou'] is None for row in r)
    assert s['mean_abs_range_error_m']==pytest.approx(.1)
    assert s['mean_abs_follow_distance_error_m']==pytest.approx(1.)
    assert s['collision_free'] is None


def test_hidden_negative_false_alarm_and_drop_on_visible_are_counted():
    events,meta=sample('board',hidden=True)
    events=[e for e in events if not (e['kind']=='target' and e['t']==1.2)]
    for e in events:
        if e['kind']=='target' and e['t']==1.8:
            e.update(valid=True,box=[1,2,4,9])
    s,_=evaluate(events,**meta)
    assert (s['tp'],s['fn'],s['fp'],s['tn'])==(9,1,1,10)
    assert s['processed_visible_recall']==1 and s['recall']==.9
    assert s['negative_false_alarm_rate']==pytest.approx(1/11)


def test_numpy_ros_bbox_and_camera_serialization(tmp_path):
    np = pytest.importorskip('numpy')
    events,meta = sample()
    for event in events:
        if event['kind']=='target': event['box']=np.asarray(event['box'],dtype=np.float32)
        if event['kind']=='camera': event['k']=np.array(event['k'],dtype=np.float64)
    events.append({'kind':'extra','t':1.,'nonfinite':np.float32(np.nan),'count':np.int32(2)})
    result = dump_run(tmp_path,events,meta)
    assert result['tp']==21
    raw=[json.loads(line) for line in (tmp_path/'events.jsonl').read_text().splitlines()]
    assert raw[-1]['nonfinite'] is None and raw[-1]['count']==2
    assert isinstance(next(x['box'][0] for x in raw if x['kind']=='target'),float)


def test_no_pose_no_camera_and_unknown_fov_do_not_pass():
    events,meta=sample()
    for removed in ('pose','camera','optical','odom','state','phase','cmd','safety'):
        s,_=evaluate([e for e in events if e['kind']!=removed],**meta)
        assert not s['evidence_complete'], removed
    s,_=evaluate([],**meta)
    assert s['precision'] is None and s['mean_abs_range_error_m'] is None
    q=project_board((3,2.36,0,0,0,0,1),EX,K,320,240,'board')
    assert q['expected'] is None


def test_reject_timing_mismatch_do_not_attribute_to_wrong_frame():
    events,meta=sample()
    for e in events:
        if e['kind']=='target': e['t']+=.01
    s,_=evaluate(events,**meta)
    assert s['tp']==0 and s['fn']==21 and not s['evidence_complete']


def test_dark_and_silent_detector_are_not_equivalent():
    events,meta=sample(scenario='static')
    for e in events:
        if e['kind']=='target': e.update(valid=False,box=None)
    events=[e for e in events if e['kind']!='optical']
    events.extend([{'kind':'raw_person','t':1+i*.05,'boxes':[]} for i in range(21)])
    s,_=evaluate(events,**meta)
    assert s['evidence_complete'] and s['detection_evidence_complete']
    assert s['recall']==0 and s['raw_person_detector']['recall']==0
    assert not s['range_evidence_available'] and s['mean_abs_range_error_m'] is None
    s,_=evaluate([e for e in events if e['kind'] not in ('raw_person','target')],**meta)
    assert not s['detection_evidence_complete'] and s['raw_person_detector']['recall'] is None


def test_contacts_need_all_sensor_heartbeats_and_lone_positive_still_counts():
    channels=contact_channels('person')
    assert len(channels)==9 and len(contact_channels('board'))==5
    messages=[dict(t=1+i*.05,channel=ch,robot_pairs=[]) for i in range(21) for ch in channels]
    assert contact_metrics(messages,'person',1.,2.)['collision_free'] is True
    missing=[e for e in messages if e['channel']!='target']
    assert contact_metrics(missing,'person',1.,2.)['collision_free'] is None
    single=dict(t=1.5,channel='target',robot_pairs=[['go2_edu::base::body','p2_board::panel::panel']])
    assert contact_metrics([single],'board',1.,2.)['collision_free'] is False


def test_cli_three_runs_aggregate_and_rejects_partial(tmp_path):
    paths=[]
    for name in ('straight','curve','stop_and_go'):
        d=tmp_path/name
        events,meta=sample(scenario=name);dump_run(d,events,meta);paths.append(str(d))
    out=str(tmp_path/'combined.json')
    assert main([*paths,'--output',out])==0
    assert json.loads((tmp_path/'combined.json').read_text())['three_follow_scenarios_recorded']
    assert main([paths[0],'--output',out])==2
