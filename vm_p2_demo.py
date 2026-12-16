#!/usr/bin/env python3
"""P2 VMware entry and viewer. Model truth is displayed only; never used for control."""
import argparse
from collections import deque
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import cv2
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from go2_interfaces.msg import TargetArray, TargetState, SafetyStatus
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from go2_interfaces.srv import SafetyEstop


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario',nargs='?',default='curve',choices=['straight','curve','stop_and_go','loss_short','loss_long'])
    parser.add_argument('--duration',type=float,default=60.)
    parser.add_argument('--headless',action='store_true')
    args=parser.parse_args()
    if not math.isfinite(args.duration) or args.duration<=0: parser.error('positive duration required')
    lock=open('/tmp/go2-p2-%s.lock'%os.getuid(),'w')
    try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError: raise SystemExit('P2 is running. Close the current P2 demo/trial first.')
    processes=subprocess.run(['ps','-C','gzserver','-C','gzclient','-o','stat='],capture_output=True,text=True)
    if any(line.strip() and not line.strip().startswith('Z') for line in processes.stdout.splitlines()):
        raise SystemExit('Gazebo is running. Close the existing simulation before launching P2.')
    repo=Path.home()/'go2_p2'
    run=Path.home()/'go2_p2_ws/runs'/('demo_'+time.strftime('%Y%m%d_%H%M%S')+'_'+args.scenario)
    run.mkdir(parents=True)
    manifest={'source':'e80ce79e197f0e4f61461941acb8e37954c02402','scenario':args.scenario,'device':'cpu','range_mode':'v1_fusion','camera':'640x360 15Hz','simulation_only':True,'duration_sim_s':args.duration}
    (run/'vm_profile.json').write_text(json.dumps(manifest,indent=2))
    print('P2 Gazebo person tracking / CPU / camera + lidar fusion',flush=True)
    print('Results:',run,flush=True)
    print('SPACE pause | R resume | E software E-stop | Q quit',flush=True)
    children=[]
    def spawn(command,name,env=None):
        log=open(run/(name+'.log'),'w')
        p=subprocess.Popen(command,cwd=repo,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,env=env)
        children.append(p);return p
    launch=spawn(['ros2','launch','go2_bringup','p2_demo.launch.py','headless:=true','target_mode:=person','range_mode:=v1_fusion','perception_device:=cpu','auto_start:=false','scenario:='+args.scenario],'launch')
    rclpy.init(args=[])
    node=rclpy.create_node('p2_vm_viewer',parameter_overrides=[Parameter('use_sim_time',value=True)])
    bridge=CvBridge()
    ctx={'image':None,'detections':[],'target':None,'state':{},'safety':None,'cmd':(0.,0.),'robot':None,'person':None,'phase':{},'valid':0,'frames':0,'estop':False,'last_frame_wall':0.,'odom':None}
    trail=deque(maxlen=900)
    def image(msg):
        try:
            ctx['image']=bridge.imgmsg_to_cv2(msg,'bgr8');ctx['frames']+=1;ctx['last_frame_wall']=time.monotonic()
        except Exception:pass
    def target(msg):
        ctx['target']=msg
        ctx['valid']=ctx['valid']+1 if msg.distance_valid and msg.tracking_status==TargetState.STATUS_TRACKING else 0
    def models(msg):
        for name,key in [('go2_edu','robot'),('target_person','person')]:
            if name in msg.name:
                p=msg.pose[msg.name.index(name)];ctx[key]=(p.position.x,p.position.y,p.position.z,p.orientation.z,p.orientation.w)
                if key=='robot':trail.append((p.position.x,p.position.y))
    def status(msg):
        try:ctx['state']=json.loads(msg.data)
        except ValueError:pass
    def phase(msg):
        try:ctx['phase']=json.loads(msg.data)
        except ValueError:pass
    node.create_subscription(Image,'/camera/image_raw',image,qos_profile_sensor_data)
    node.create_subscription(TargetArray,'/perception/detections',lambda m:ctx.update(detections=list(m.targets)),qos_profile_sensor_data)
    node.create_subscription(TargetState,'/p2/target',target,qos_profile_sensor_data)
    node.create_subscription(SafetyStatus,'/safety/status',lambda m:ctx.update(safety=m),10)
    node.create_subscription(String,'/p2/state',status,10)
    node.create_subscription(String,'/p2/fixture/phase',phase,10)
    node.create_subscription(Twist,'/cmd_vel',lambda m:ctx.update(cmd=(m.linear.x,m.angular.z)),10)
    node.create_subscription(ModelStates,'/gazebo/model_states',models,qos_profile_sensor_data)
    node.create_subscription(Odometry,'/odom',lambda m:ctx.update(odom=(m.pose.pose.position.x,m.pose.pose.position.y)),qos_profile_sensor_data)
    enable=node.create_client(SetBool,'/p2/enable')
    start=node.create_client(Trigger,'/p2/fixture/start')
    estop=node.create_client(SafetyEstop,'/safety/estop')
    def set_enable(value):
        req=SetBool.Request();req.data=value
        return enable.call_async(req) if enable.service_is_ready() else None
    def set_estop(value):
        req=SafetyEstop.Request();req.engage=value;req.reason='vm_viewer_operator'
        return estop.call_async(req) if estop.service_is_ready() else None
    telemetry=open(run/'viewer_telemetry.jsonl','w')
    last_telemetry=0.;last_draw=0.;last_print=0.;last_screenshot=0.
    ready_deadline=time.monotonic()+100.; recorder=None;armed=False;started=False;stopping=False
    window='P2 Gazebo - autonomous person tracking'
    if not args.headless:
        cv2.namedWindow(window,cv2.WINDOW_NORMAL);cv2.resizeWindow(window,1160,720)
    def text(frame,s,x,y,color=(220,230,240),scale=.52):
        cv2.putText(frame,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,color,1,cv2.LINE_AA)
    def draw():
        frame=np.full((720,1160,3),(23,19,17),np.uint8)
        text(frame,'P2 | AUTONOMOUS PERSON FOLLOWING',24,35,(240,220,80),.78)
        text(frame,'Gazebo kinematic simulation | CPU | Camera + LiDAR | 640 x 360',24,62)
        im=ctx['image']
        if im is not None:
            im=im.copy()
            for t in ctx['detections']:
                if t.tracking_status!=TargetState.STATUS_TRACKING:continue
                x1,y1,x2,y2=map(int,t.bbox)
                cv2.rectangle(im,(x1,y1),(x2,y2),(80,230,80),2)
                text(im,'person ID %d  %.2f'%(t.target_id,t.confidence),max(4,x1),max(20,y1-8),(80,230,80))
            frame[90:450,20:660]=cv2.resize(im,(640,360))
        else:text(frame,'Waiting for Gazebo camera...',80,270)
        safety=ctx['safety'];state=ctx['state'];target_msg=ctx['target']
        st=state.get('state','STARTING');color=(80,225,100) if st=='FOLLOW' else (80,190,255)
        text(frame,'STATE: '+st,24,495,color,.80)
        text(frame,'Reason: '+state.get('reason','waiting_for_inputs'),24,527)
        dist='%.2f m'%target_msg.distance if target_msg and target_msg.distance_valid else 'unavailable'
        ident=str(target_msg.target_id) if target_msg else '-'
        text(frame,'Target ID: '+ident+'     Fused range: '+dist,24,558)
        text(frame,'Final command: vx %.3f m/s   yaw %.3f rad/s'%ctx['cmd'],24,588)
        text(frame,'Safety: '+(safety.active_reason if safety else 'waiting'),24,618)
        elapsed=ctx['phase'].get('elapsed_s',0.)
        text(frame,'Scenario: %s | %.1f / %.0f sim s'%(args.scenario,elapsed,args.duration),24,650)
        text(frame,'SPACE pause   R resume   E E-stop   Q quit',24,692,(240,220,80),.57)
        # Truth is restricted to this viewer, matching the repository evaluation separation.
        x0,y0,w,h=690,120,445,470
        cv2.rectangle(frame,(x0,y0),(x0+w,y0+h),(80,80,80),1)
        text(frame,'TOP VIEW (display / evaluation only)',690,96,(170,180,190),.46)
        def xy(x,y):return (int(x0+20+(x+1)*29),int(y0+h/2-y*60))
        for x in range(0,13,2):
            p=xy(x,0);cv2.line(frame,(p[0],y0),(p[0],y0+h),(45,43,40),1);text(frame,str(x)+'m',p[0]-7,y0+h+22,scale=.4)
        if len(trail)>1:cv2.polylines(frame,[np.array([xy(x,y) for x,y in trail],np.int32)],False,(180,160,60),2)
        if ctx['robot']:
            x,y,z,qz,qw=ctx['robot'];p=xy(x,y);cv2.circle(frame,p,9,(240,190,50),-1)
            yaw=2*math.atan2(qz,qw);cv2.arrowedLine(frame,p,xy(x+.5*math.cos(yaw),y+.5*math.sin(yaw)),(240,190,50),2)
            text(frame,'Go2',p[0]-15,p[1]+26,(240,190,50),.42)
        if ctx['person']:
            x,y,z,_,_=ctx['person']
            if z<10:
                p=xy(x,y);cv2.circle(frame,p,10,(70,225,100),-1);text(frame,'Person',p[0]-22,p[1]-19,(70,225,100),.42)
        text(frame,'Blue: robot / Green: visual target',690,640,scale=.45)
        text(frame,'Results saved automatically on exit',690,670,scale=.45)
        return frame
    signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.01)
            wall=time.monotonic()
            if launch.poll() is not None:raise RuntimeError('Gazebo launch exited; see '+str(run/'launch.log'))
            if not armed and ctx['valid']>=3 and ctx['safety'] and ctx['safety'].safe_to_move:
                if recorder is None:
                    env=dict(os.environ);env['PYTHONPATH']=str(repo/'go2_tests')+':'+env.get('PYTHONPATH','')
                    recorder=spawn(['python3','-m','go2_tests.p2_record','--scenario',args.scenario,'--range-mode','v1_fusion','--target-mode','person','--duration',str(args.duration),'--reference','2.2','--wall-timeout','600','--output',str(run/'evidence'),'--ready-file',str(run/'ready')],'record',env)
                if (run/'ready').exists() and enable.service_is_ready():set_enable(True);armed=True
            if armed and not started and ctx['state'].get('state')=='FOLLOW' and start.service_is_ready():
                start.call_async(Trigger.Request());started=True;print('Following started.',flush=True)
            if not started and wall>ready_deadline:raise RuntimeError('Inputs did not become ready in 100s; see launch.log')
            elapsed=ctx['phase'].get('elapsed_s',0.)
            if started and elapsed>=args.duration+.6:break
            if wall-last_telemetry>=.1:
                telemetry.write(json.dumps({'wall':wall,'sim':node.get_clock().now().nanoseconds*1e-9,'state':ctx['state'],'phase':ctx['phase'],'cmd':ctx['cmd'],'odom':ctx['odom']})+'\n');last_telemetry=wall
            if wall-last_print>5:
                print('state=%s reason=%s elapsed=%.1fs vx=%.3f'% (ctx['state'].get('state'),ctx['state'].get('reason'),elapsed,ctx['cmd'][0]),flush=True);last_print=wall
            if wall-last_draw>=.12:
                frame=draw();last_draw=wall
                if wall-last_screenshot>=3:cv2.imwrite(str(run/'preview.jpg'),frame);last_screenshot=wall
                if not args.headless:
                    cv2.imshow(window,frame);key=cv2.waitKey(1)&255
                    if key in (ord('q'),27):break
                    if key==32:set_enable(False)
                    if key==ord('e'):set_estop(True)
                    if key==ord('r'):
                        if ctx['safety'] and ctx['safety'].estop_active:set_estop(False)
                        else:set_enable(True)
                    if cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:break
    except KeyboardInterrupt:pass
    finally:
        if enable.service_is_ready():
            f=set_enable(False)
            if f is not None:rclpy.spin_until_future_complete(node,f,timeout_sec=2.)
        telemetry.close()
        # Let the recorder finish after the requested simulated interval.
        if recorder and recorder.poll() is None and started and ctx['phase'].get('elapsed_s',0.)>=args.duration:
            try:recorder.wait(timeout=5)
            except subprocess.TimeoutExpired:pass
        for p in reversed(children):
            if p.poll() is None:
                try:os.killpg(p.pid,signal.SIGINT)
                except ProcessLookupError:pass
        for p in reversed(children):
            try:p.wait(timeout=6)
            except subprocess.TimeoutExpired:
                try:os.killpg(p.pid,signal.SIGTERM)
                except ProcessLookupError:pass
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        cv2.destroyAllWindows()
        print('P2 stopped. Evidence:',run,flush=True)
        (Path.home()/'go2_p2_ws/latest_demo.txt').write_text(str(run)+'\n')


if __name__=='__main__':main()

