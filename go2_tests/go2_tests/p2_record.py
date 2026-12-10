"""Passive ROS2 recorder for the isolated, single-target P2 Gazebo course fixture.

Run before enabling/starting the fixture. Only the fixture start service (elsewhere)
starts a test; the recorder never publishes velocity, detection, or fixture truth.
"""
import argparse
import json
import math
from pathlib import Path
import time

from go2_tests.p2_evaluation import dump_run, finite


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec*1.e-9


def tfvec(trans, rot):
    return [trans.x,trans.y,trans.z,rot.x,rot.y,rot.z,rot.w]


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--scenario', required=True, choices=('straight','curve','stop_and_go','static','loss_short','loss_long'))
    p.add_argument('--range-mode', choices=('monocular','v1_fusion'),default='monocular')
    p.add_argument('--target-mode', choices=('person','board'),default='person')
    p.add_argument('--light',default='normal',help='Manually supplied setup label; not a measured light level')
    p.add_argument('--duration',type=float,default=60.,help='Gazebo seconds from fixture start')
    p.add_argument('--reference',type=float,default=1.5,help='Actual configured follow distance, metres')
    p.add_argument('--wall-timeout',type=float,default=240.,help='Total wall seconds including readiness')
    p.add_argument('--output',type=Path,required=True,help='Fresh output directory')
    p.add_argument('--ready-file',type=Path,help='Fresh sentinel outside --output; written after source-time synchronized inputs appear')
    a=p.parse_args(argv)
    if not all(finite(n) and n>0 for n in (a.duration,a.reference,a.wall_timeout)):
        p.error('duration, reference and wall timeout must be positive and finite')
    if a.output.exists() and any(a.output.iterdir()): p.error('output directory must be fresh')
    if a.ready_file is not None and (a.ready_file.exists() or not a.ready_file.parent.is_dir()
            or a.ready_file.resolve().is_relative_to(a.output.resolve())):
        p.error('ready file must be fresh, have an existing parent and be outside output')
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from gazebo_msgs.srv import GetEntityState
    from gazebo_msgs.msg import ContactsState
    from geometry_msgs.msg import PointStamped, Twist
    from go2_interfaces.msg import TargetState, TargetArray, SafetyStatus
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CameraInfo, Imu
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener, TransformException
    rclpy.init(args=[])
    node=Node('p2_course_recorder',parameter_overrides=[Parameter('use_sim_time',value=True)])
    events=[]; ctx={'start':None,'last_cam':None,'last_phase':None,'first_run_pose':False,'ready':False,'last_seen':{},'pose_replies':0,'pose_failures':0,'pose_error':None,'phase_seen':set(),'matching_phase':None}
    now=lambda:node.get_clock().now().nanoseconds*1.e-9
    def add(kind,t,**fields):
        if finite(t) and t>0:
            events.append(dict(kind=kind,t=t,**fields))
            if kind!='camera' or (fields.get('optical_from_base') and fields.get('rectified')):
                ctx['last_seen'][kind]=t
    buffer=Buffer(); listener=TransformListener(buffer,node)
    def cam(m):
        source=stamp(m)
        try:
            tf=buffer.lookup_transform(m.header.frame_id,'base',Time()).transform  # static URDF transform
            ex=tfvec(tf.translation,tf.rotation)
        except TransformException: ex=None
        add('camera',source,k=[float(x) for x in m.k],width=m.width,height=m.height,optical_from_base=ex,
            rectified=all(abs(d)<1.e-9 for d in m.d))
        ctx['last_cam']=source
    def detection(m):
        valid=bool(m.tracking_status==TargetState.STATUS_TRACKING and m.distance_valid and
                   finite(m.distance) and m.distance>0 and all(finite(x) for x in m.bbox))
        add('target',stamp(m),valid=valid,distance=float(m.distance) if valid else None,
            target_id=int(m.target_id),box=[float(x) for x in m.bbox] if valid else None)
    def raw_detection(m):
        boxes = [[float(x) for x in t.bbox] for t in m.targets if t.class_name=='person' and
                 t.tracking_status==TargetState.STATUS_TRACKING and all(finite(x) for x in t.bbox)]
        add('raw_person',stamp(m),boxes=boxes)
    def optical(m):
        add('optical',stamp(m),depth=float(m.point.z) if finite(m.point.z) else None)
    def state(m):
        try: obj=json.loads(m.data)
        except (ValueError,TypeError): return
        if isinstance(obj,dict) and 'state' in obj:
            add('state',now(),state=obj['state'],reason=obj.get('reason'))
    def phase(m):
        try: obj=json.loads(m.data)
        except (ValueError,TypeError): return
        ctx['phase_seen'].add(str(obj.get('scenario')))
        if obj.get('scenario')!=a.scenario: return
        ctx['matching_phase']={k:obj.get(k) for k in ('phase','running','placement_ack','elapsed_s')}
        src=float(obj['stamp_ns'])*1.e-9
        if obj.get('running') and ctx['start'] is None:
            ctx['start']=src-float(obj['elapsed_s'])
        add('phase',src,phase=obj.get('phase'),running=obj.get('running'),placement_ack=obj.get('placement_ack'))
        ctx['last_phase']=src
    def odom(m):
        pos=m.pose.pose.position
        if finite(pos.x) and finite(pos.y): add('odom',stamp(m),x=pos.x,y=pos.y)
    def imu(m):
        w=m.angular_velocity
        if m.angular_velocity_covariance[0]!=-1 and all(finite(v) for v in (w.x,w.y,w.z)):
            add('imu',stamp(m),angular_speed_rps=math.sqrt(w.x*w.x+w.y*w.y+w.z*w.z))
    def safety(m):
        add('safety',stamp(m),risk=int(m.risk_level),estop=m.estop_active,
            reason=m.active_reason,min_obstacle_m=m.min_obstacle_distance if finite(m.min_obstacle_distance) else None)
    def cmd(m):
        if finite(m.linear.x) and finite(m.angular.z):
            add('cmd',now(),vx=m.linear.x,wz=m.angular.z)
    for typ,topic,callback in ((CameraInfo,'/camera/camera_info',cam),(TargetState,'/p2/target',detection),
            (PointStamped,'/p2/optical_point',optical),(String,'/p2/state',state),(String,'/p2/fixture/phase',phase),
            (Odometry,'/odom',odom),(Imu,'/imu/data',imu),(SafetyStatus,'/safety/status',safety),(Twist,'/cmd_vel',cmd)):
        node.create_subscription(typ,topic,callback,qos_profile_sensor_data)
    if a.target_mode=='person':
        node.create_subscription(TargetArray,'/perception/detections',raw_detection,qos_profile_sensor_data)
    from go2_tests.p2_evaluation import contact_channels
    def record_contact(m,channel):
        robot_pairs=[]
        for item in m.states:
            pair=(item.collision1_name,item.collision2_name)
            # Gazebo scoped name either model::link::collision or world::model::...
            if any('go2_edu' in name.split('::') for name in pair): robot_pairs.append(list(pair))
        add('contact',stamp(m),channel=channel,robot_pairs=robot_pairs)
    for channel in contact_channels(a.target_mode):
        node.create_subscription(ContactsState,'/p2/contacts/'+channel,
                                 lambda msg,c=channel:record_contact(msg,c),qos_profile_sensor_data)
    client=node.create_client(GetEntityState,'/gazebo/get_entity_state')
    pending=None
    def sample():
        nonlocal pending
        if pending and pending.done():
            try:
                res=pending.result()
                ctx['pose_replies']+=1
                if res.success:
                    s=res.state.pose
                    pose=tfvec(s.position,s.orientation)
                    if all(finite(v) for v in pose):
                        t=stamp(res); add('pose',t,tf=pose)
                        if ctx['start'] is not None and ctx['start']<=t<ctx['start']+min(5.,a.duration):
                            ctx['first_run_pose']=True
                else:
                    ctx['pose_failures']+=1
                    ctx['pose_error']='GetEntityState success=false'
            except Exception as err:
                ctx['pose_error']=str(err)
                node.get_logger().warn(str(err))
            pending=None
        if not pending and client.service_is_ready():
            req=GetEntityState.Request()
            req.name='p2_board' if a.target_mode=='board' else 'target_person'
            req.reference_frame='go2_edu'
            pending=client.call_async(req)
    node.create_timer(.025,sample)
    wall=time.monotonic(); interrupted=False; missing_truth=False
    try:
        while rclpy.ok() and time.monotonic()-wall<a.wall_timeout:
            rclpy.spin_once(node,timeout_sec=.05)
            if not ctx['ready'] and now()>0:
                required=('camera','pose','state','odom','cmd','safety','phase')
                stamp_now=now()
                if all(-.02 <= stamp_now-ctx['last_seen'].get(k,-math.inf) <= .50 for k in required):
                    ctx['ready']=True
                    if a.ready_file is not None:
                        with a.ready_file.open('x',encoding='utf-8') as marker:
                            marker.write(json.dumps({'stamp_s':stamp_now,'streams':list(required)})+'\n')
            if ctx['start'] is not None:
                if now() >= ctx['start']+min(5.,a.duration) and not ctx['first_run_pose']:
                    missing_truth=True
                    break
                if now() >= ctx['start']+a.duration+.4: break
    except KeyboardInterrupt: interrupted=True
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    if ctx['start'] is None or missing_truth:
        a.output.mkdir(parents=True,exist_ok=True)
        if missing_truth: cause='fixture running, actual measured target truth unavailable at start'
        elif not ctx['phase_seen']: cause='no fixture phase received; trigger request outcome unknown to passive recorder'
        elif ctx['matching_phase'] is None: cause='phase received only for other scenario(s)'
        else: cause='matching phase received but never running; trigger request outcome unknown to passive recorder'
        failure={'error':cause,'source':'Gazebo simulation',
                 'scenario':a.scenario,'target_mode':a.target_mode,'streams_seen':sorted({e['kind'] for e in events}),
                 'phases_scenarios_seen':sorted(ctx['phase_seen']),'last_matching_phase':ctx['matching_phase'],
                 'get_entity_state_replies':ctx['pose_replies'],'get_entity_state_negative_replies':ctx['pose_failures'],
                 'get_entity_state_last_error':ctx['pose_error']}
        (a.output/'failure.json').write_text(json.dumps(failure,indent=2)+'\n',encoding='utf-8')
        print(json.dumps(failure)); return 2
    meta=dict(scenario=a.scenario,light=a.light,reference=a.reference,start=ctx['start'],
              duration=a.duration,target_mode=a.target_mode,range_mode=a.range_mode)
    summary=dump_run(a.output,events,meta)
    print(json.dumps(summary,ensure_ascii=False,allow_nan=False))
    return 0 if summary['evidence_complete'] and not interrupted else 2


if __name__=='__main__':
    raise SystemExit(main())
