"""Simulation-only P2 metrics. Truth is never used by the controller."""
import argparse
import bisect
import csv
import json
import math
import numbers
from pathlib import Path

FOLLOW_SCENES = ('straight', 'curve', 'stop_and_go')
MAX_POSE_SKEW = 0.08  # reject unmatched image/pose pairs, never fill a missing pose
MAX_CAMERA_GAP = 0.20  # course instrumentation completeness, not a V1 latency gate


def contact_channels(mode):
    names=('target','wall_north','wall_south','wall_east','wall_west')
    return names+(('pillar_nw','pillar_ne','pillar_sw','pillar_se') if mode=='person' else ())


def contact_metrics(events, mode, start, end):
    coverage, pair_samples, active = {}, 0, {}
    for channel in contact_channels(mode):
        records=sorted((e for e in events if e['channel']==channel and start<=e['t']<=end),
                       key=lambda e:e['t'])
        times=[start]+[e['t'] for e in records]+[end]
        gap=max(b-a for a,b in zip(times,times[1:]))
        coverage[channel]={'samples':len(records),'max_gap_s':gap,'covered':bool(records) and gap<=.2}
        for e in records:
            pairs=e.get('robot_pairs',[])
            if pairs:
                pair_samples+=1
                for pair in pairs:
                    key=' / '.join(sorted(pair));active[key]=active.get(key,0)+1
    fully=all(v['covered'] for v in coverage.values())
    # Any positive observation establishes contact even if another channel dropped.
    return {'collision_free':False if pair_samples else (True if fully else None),
            'scope':'physical robot contacts with target, walls and any instrumented pillars in this scene only',
            'all_channels_covered':fully,'robot_contact_positive_samples':pair_samples,
            'pairs_positive_samples':active,'channels':coverage}


def finite(x):
    return x is not None and math.isfinite(x)


def mean(values):
    return sum(values) / len(values) if values else None


def rotate(q, p):
    x, y, z, w = q
    a, b, c = p
    u, v, s = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*u+y*s-z*v, b+w*v+z*u-x*s, c+w*s+x*v-y*u)


def apply(tf, p):
    return tuple(a+b for a, b in zip(tf[:3], rotate(tf[3:], p)))


def project_board(board, optical_from_base, k, width, height, target_mode='board'):
    """Rigid transforms: measured board -> Gazebo base -> camera optical.
    Supports the rectified, zero-distortion, unobstructed P2 Gazebo room only.
    Return unknown for partial/crossing silhouettes, not mislabeled negatives.
    """
    if min(width, height, k[0], k[4]) <= 0:
        raise ValueError('invalid camera calibration')
    if target_mode == 'board':
        points = [(-.01,y,z) for y in (-.25,.25) for z in (-.15,.15)]
        anchor = (-.01,0,0)
    elif target_mode == 'person':
        # Unoccluded single stand.dae: measured mesh envelope above floor, NOT a silhouette.
        # Mesh/skin bounding boxes are not per-frame YOLO labels. Use projection of a
        # declared torso reference point for association; do not compute person IoU.
        points = [(x,y,z) for x in (-.225170,.112028)
                  for y in (-.954866,.954867) for z in (0.,1.514255)]
        anchor = (0,0,.757)
    else:
        raise ValueError('unknown target mode')
    pts = [apply(optical_from_base, apply(board,p)) for p in points]
    center = apply(board, anchor)
    depth = apply(optical_from_base, center)[2]
    out = {'expected': None, 'truth_z_m': depth, 'truth_distance_m': math.hypot(*center[:2]),
           'truth_box': None, 'truth_center_px':None}
    if depth > .05:
        cx,cy,_ = apply(optical_from_base,center)
        out['truth_center_px'] = (k[0]*cx/depth+k[2], k[4]*cy/depth+k[5])
    if max(p[2] for p in pts) <= 0.05:
        out['expected'] = False
        return out
    if min(p[2] for p in pts) <= 0.05:
        return out
    uu = [k[0]*p[0]/p[2]+k[2] for p in pts]
    vv = [k[4]*p[1]/p[2]+k[5] for p in pts]
    box = [min(uu), min(vv), max(uu), max(vv)]
    out['truth_box'] = box
    if box[2] < 0 or box[3] < 0 or box[0] >= width or box[1] >= height:
        out['expected'] = False
    elif box[0] >= 0 and box[1] >= 0 and box[2] < width and box[3] < height:
        out['expected'] = True
    return out


def iou(a, b):
    if not a or not b or len(a) != 4 or len(b) != 4:
        return 0.
    area = lambda r: max(0,r[2]-r[0])*max(0,r[3]-r[1])
    inter = area([max(a[0],b[0]), max(a[1],b[1]), min(a[2],b[2]), min(a[3],b[3])])
    union = area(a)+area(b)-inter
    return inter/union if union > 0 else 0.


class Series:
    def __init__(self, events):
        self.events = sorted(events, key=lambda x: x['t'])
        self.times = [e['t'] for e in self.events]

    def near(self, t, tolerance):
        i = bisect.bisect_left(self.times, t)
        candidates = self.events[max(0,i-1):i+1]
        if not candidates:
            return None
        best = min(candidates, key=lambda e: abs(t-e['t']))
        return best if abs(t-best['t']) <= tolerance else None


def evaluate(events, scenario, light, reference, start, duration, target_mode='person', range_mode='monocular'):
    buckets = {}
    for e in events:
        buckets.setdefault(e['kind'], []).append(e)
    series = {k: Series(buckets.get(k, [])) for k in
              ('camera','pose','target','optical','state','odom','safety','cmd','phase','contact','imu','raw_person')}
    end = start+duration
    camera = {e['t']:e for e in series['camera'].events if start <= e['t'] <= end}
    rows, tp, fp, fn, tn = [], 0, 0, 0, 0
    detect_losses, prev = 0, None
    raw_counts=dict(processed_positive=0,processed_negative=0,tp=0,fp=0,fn=0,negative_false_alarm_frames=0)
    for t,c in sorted(camera.items()):
        p = series['pose'].near(t,MAX_POSE_SKEW)
        r = {'time_s':t-start, 'expected':None,'label':None,'truth_z_m':None,
             'truth_distance_m':None,'estimated_z_m':None,'estimated_distance_m':None,
             'pose_skew_ms':None, 'bbox_iou':None,'state':None, 'phase':None}
        if p and c['optical_from_base'] and c.get('rectified',True):
            gt = project_board(p['tf'],c['optical_from_base'],c['k'],c['width'],c['height'],target_mode)
            box = gt.pop('truth_box')
            center_px = gt.pop('truth_center_px')
            r.update(gt)
            r['pose_skew_ms']=1000*abs(t-p['t'])
        else:
            box = center_px = None
        det = series['target'].near(t,0.00001)  # same source Image, not a hold-last estimate
        r['received_output_for_image']=det is not None
        measured = bool(det and det['valid'])
        expected = r['expected']
        if expected is not None:
            r['bbox_iou']=iou(det['box'],box) if measured and target_mode=='board' else None
            associated = False
            if measured and expected:
                if target_mode == 'board':
                    associated = r['bbox_iou'] >= .5
                elif center_px:
                    u,v=center_px; x0,y0,x1,y1=det['box']
                    associated = x0 <= u <= x1 and y0 <= v <= y1
            match=bool(measured and expected and associated)
            if match:
                tp+=1; r['label']='TP'
            else:
                if expected: fn+=1
                if measured: fp+=1
                if not expected and not measured: tn+=1
                r['label']=('FP+FN' if expected and measured else 'FN' if expected else 'FP' if measured else 'TN')
            if prev is True and not match: detect_losses+=1
            prev=match
            if match:
                r['estimated_distance_m']=det['distance']
                z=series['optical'].near(t,0.00001)
                if z and finite(z['depth']) and z['depth']>0: r['estimated_z_m']=z['depth']
        else:
            prev=None
        raw=series['raw_person'].near(t,.00001)
        r['raw_person_candidates']=len(raw['boxes']) if raw is not None else None
        if raw is not None and expected is not None and target_mode=='person':
            if expected:
                u,v=center_px
                is_match=any(x0<=u<=x1 and y0<=v<=y1 for x0,y0,x1,y1 in raw['boxes'])
                raw_counts['processed_positive']+=1
                raw_counts['tp']+=int(is_match); raw_counts['fn']+=int(not is_match)
                raw_counts['fp']+=len(raw['boxes'])-int(is_match)
            else:
                raw_counts['processed_negative']+=1
                raw_counts['fp']+=len(raw['boxes'])
                raw_counts['negative_false_alarm_frames']+=int(bool(raw['boxes']))
        imu=series['imu'].near(t,.05)
        r['camera_aligned_imu_angular_speed_rps']=imu['angular_speed_rps'] if imu else None
        for name,tol in [('state',0.15),('phase',0.15)]:
            val=series[name].near(t,tol)
            if val: r[name]=val.get(name)
        rows.append(r)
    def within(k): return [e for e in series[k].events if start<=e['t']<=end]
    states=[e['state'] for e in within('state')]
    state_entries=[s for i,s in enumerate(states) if i==0 or s!=states[i-1]]
    odom=within('odom')
    travel=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(odom,odom[1:]))
    truth=[r for r in rows if r['expected'] is True]
    depth_pairs=[(r['estimated_z_m'],r['truth_z_m']) for r in rows
                 if finite(r['estimated_z_m']) and finite(r['truth_z_m']) and r['truth_z_m']>0]
    range_bins={}
    for z,actual in depth_pairs:
        b=math.floor(actual*2)/2
        range_bins.setdefault(f'{b:.1f}–{b+0.5:.1f} m',[]).append(abs(z-actual)/actual)
    tracking=[r for r in truth if str(r['state']).upper() in ('FOLLOW','FOLLOWING','TRACKING')]
    gaps=[b['time_s']-a['time_s'] for a,b in zip(rows,rows[1:])]
    gap=max([rows[0]['time_s'],duration-rows[-1]['time_s']]+gaps) if rows else None
    valid=sum(r['expected'] is not None for r in rows)
    processed_visible=[r for r in rows if r['expected'] is True and r['received_output_for_image']]
    faults=[]
    if not rows or gap > MAX_CAMERA_GAP: faults.append('missing camera coverage')
    if not rows or valid/len(rows)<.95: faults.append('missing pose/calibration or ambiguous FOV')
    for stream in ('state','odom','safety','phase','cmd'):
        trace=within(stream)
        if not trace:
            faults.append('missing '+stream)
        else:
            times=[start]+[e['t'] for e in trace]+[end]
            if max(b-a for a,b in zip(times,times[1:]))>0.75:
                faults.append('incomplete '+stream+' coverage')
    def state_cmds(state):
        values=[]
        for e in within('cmd'):
            # Avoid reporting old commands in the first or last 100 ms of a transition.
            st=[series['state'].near(e['t']+dt,.10) for dt in (-.10,0,.10)]
            if all(s and s['state']==state for s in st): values.append(e)
        return values
    def absmax(seq,key):
        return max((abs(e[key]) for e in seq),default=None)
    during_search=state_cmds('SEARCH')
    during_stop=state_cmds('STOPPED')
    if not truth: faults.append('no visible reference target')
    detector_faults=[issue for issue in faults if issue in
                     ('missing camera coverage','missing pose/calibration or ambiguous FOV','no visible reference target')]
    # Explicit LOST outputs / empty raw arrays are evidence; a silent detector is not.
    alive=[r['time_s'] for r in rows if r['received_output_for_image'] or r['raw_person_candidates'] is not None]
    if not alive:
        detector_faults.append('no source-stamped detector/selected-output heartbeat')
    elif max(b-a for a,b in zip([0.]+alive,alive+[duration]))>.75:
        detector_faults.append('incomplete source-stamped detector/selected-output heartbeat')
    faults.extend(reason for reason in detector_faults if reason not in faults)
    if not depth_pairs and scenario!='static': faults.append('no matched optical depth')
    raw_counts['recall']=raw_counts['tp']/raw_counts['processed_positive'] if raw_counts['processed_positive'] else None
    raw_counts['precision']=raw_counts['tp']/(raw_counts['tp']+raw_counts['fp']) if raw_counts['tp']+raw_counts['fp'] else None
    raw_counts['negative_false_alarm_rate']=(raw_counts['negative_false_alarm_frames']/raw_counts['processed_negative']
                                            if raw_counts['processed_negative'] else None)
    contacts=contact_metrics(within('contact'),target_mode,start,end)
    paired_imu=[r['camera_aligned_imu_angular_speed_rps'] for r in rows
                if finite(r['camera_aligned_imu_angular_speed_rps'])]
    # These summarize tracking availability, not an invented teacher pass/fail score.
    summary=dict(schema='p2.gazebo.v1',target_mode=target_mode,range_mode=range_mode,
        association_method=('fixture board projected IoU >= .5' if target_mode=='board' else
                            'single unoccluded stand.dae: projected model torso inside estimated bbox; proxy, not labeled person IoU'),
        light_label_source='operator supplied setup label, not lux measurement',
        distance_reference=('front face center' if target_mode=='board' else 'model torso nominal z=0.757 m; not a taped anatomical point'),
        scenario=scenario,light=light,reference_m=reference,
        duration_s=duration, camera_frames=len(rows), independently_labeled_frames=valid,
        max_camera_coverage_gap_s=gap, processed_source_frames=sum(r['received_output_for_image'] for r in rows),
        processed_visible_frames=len(processed_visible),
        processed_visible_recall=mean([int(r['label']=='TP') for r in processed_visible]),
        tp=tp,fp=fp,fn=fn,tn=tn,
        precision=tp/(tp+fp) if tp+fp else None,recall=tp/(tp+fn) if tp+fn else None,
        negative_frames=sum(r['expected'] is False for r in rows),
        negative_false_alarm_rate=(sum(r['label']=='FP' for r in rows)/sum(r['expected'] is False for r in rows)
                                   if any(r['expected'] is False for r in rows) else None),
        detection_loss_episodes=detect_losses, state_transitions=state_entries,
        follow_state_loss_entries=sum(str(s).upper()=='LOST' for s in state_entries),
        follow_state_fraction=sum(str(r['state']).upper() in ('FOLLOW','FOLLOWING','TRACKING') for r in rows)/len(rows) if rows else None,
        follow_success_fraction=sum(r['label']=='TP' for r in tracking)/len(truth) if truth else None,
        follow_error_all_visible_frames_m=mean([abs(r['truth_distance_m']-reference) for r in truth]),
        mean_abs_follow_distance_error_m=mean([abs(r['truth_distance_m']-reference) for r in tracking]),
        mean_abs_range_error_m=mean([abs(z-a) for z,a in depth_pairs]),
        mean_relative_range_error=mean([abs(z-a)/a for z,a in depth_pairs]),
        depth_matched_frames=len(depth_pairs), depth_bins={k:{'n':len(v),'mean_relative_error':mean(v)} for k,v in range_bins.items()},
        odom_travel_m=travel if len(odom)>1 else None,
        imu_diagnostic={'max_stamp_skew_s':.05,'paired_frames':len(paired_imu),
                        'body_angular_speed_rms_rps':math.sqrt(mean([x*x for x in paired_imu])) if paired_imu else None,
                        'role':'optional camera-timed motion diagnostic; no motion compensation or causal claim'},
        search_final_cmd_samples=len(during_search),search_max_abs_final_linear_mps=absmax(during_search,'vx'),
        stopped_final_cmd_samples=len(during_stop),stopped_max_abs_final_linear_mps=absmax(during_stop,'vx'),
        stopped_max_abs_final_angular_rps=absmax(during_stop,'wz'),
        estop_observed=any(e.get('estop',False) for e in within('safety')),
        contact_evidence=contacts, collision_free=contacts['collision_free'],
        detection_evidence_complete=not detector_faults, detection_evidence_issues=detector_faults,
        range_evidence_available=bool(depth_pairs), range_evidence_note=None if depth_pairs else 'no matched optical depth; no range score',
        raw_person_detector=raw_counts if target_mode=='person' else None,
        evidence_complete=not faults, evidence_issues=faults)
    return summary, rows


def native(obj):
    """Normalize ROS numpy scalar fields + explicitly mark non-finite values as missing."""
    if isinstance(obj,bool) or isinstance(obj,str) or obj is None:
        return obj
    if isinstance(obj,numbers.Integral):
        return int(obj)
    if isinstance(obj,numbers.Real):
        return float(obj) if math.isfinite(obj) else None
    if isinstance(obj,dict):
        return {k:native(v) for k,v in obj.items()}
    if isinstance(obj,(tuple,list)):
        return [native(v) for v in obj]
    # Some ROS fields use array.array or ndarray. Never stringify numeric data.
    if hasattr(obj,'tolist'): return native(obj.tolist())
    raise TypeError('unsupported raw trace type '+type(obj).__name__)


def dump_run(output, events, metadata):
    d=Path(output); d.mkdir(parents=True,exist_ok=True)
    events=native(events)
    summary, rows=evaluate(events,**metadata)
    (d/'parameters.json').write_text(json.dumps(metadata,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    (d/'events.jsonl').write_text(''.join(json.dumps(e,allow_nan=False)+'\n' for e in events),encoding='utf-8')
    (d/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8')
    if rows:
        with (d/'frames.csv').open('w',encoding='utf-8',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=rows[0]); writer.writeheader(); writer.writerows(rows)
    return summary


def main(argv=None):
    p=argparse.ArgumentParser(description='Combine P2 sim runs; this is not real-robot data or a V1 benchmark.')
    p.add_argument('runs', nargs='+', type=Path);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args(argv)
    reports=[json.loads((s/'summary.json' if s.is_dir() else s).read_text(encoding='utf-8')) for s in args.runs]
    if any(r.get('schema')!='p2.gazebo.v1' for r in reports): p.error('unexpected summary schema')
    modes={r.get('target_mode') for r in reports}
    if len(modes)!=1: p.error('aggregate person and board separately')
    seen={r['scenario'] for r in reports if r.get('evidence_complete')}
    result={'three_follow_scenarios_recorded':all(s in seen for s in FOLLOW_SCENES),
            'missing_complete_scenarios':sorted(set(FOLLOW_SCENES)-seen),'runs':reports,
            'per_light_counts':{light:{k:sum(r[k] for r in reports if r['light']==light)
                                       for k in ('tp','fp','fn','tn','negative_frames')}
                                for light in sorted({r['light'] for r in reports})},
            'physical_tape_measurement':'not performed','collision_scope':'per-run instrumented target, walls and pillars; null means heartbeat evidence incomplete'}
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    return 0 if result['three_follow_scenarios_recorded'] else 2


if __name__=='__main__':
    raise SystemExit(main())
