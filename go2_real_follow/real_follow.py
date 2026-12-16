#!/usr/bin/env python3
"""Real Go2 low speed person follower. Hardware motion only after click + S.
Camera intrinsics are nominal; range must be supported by measured lidar points.
"""
import argparse
from collections import deque
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import signal
import threading
import time
import fcntl

import cv2
import numpy as np
from real_guard import command_gate


def rotation(r,p,y):
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]],dtype=np.float32)


def actuator(shared,cloud_q,exit_event,run,iface,allow_motion):
    import rclpy
    from sensor_msgs.msg import PointCloud2
    from unitree_go.msg import SportModeState,LowState
    from go2_driver.sensor_transforms import extract_pointcloud2_xyz_intensity
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.go2.sport.sport_client import SportClient
    ChannelFactoryInitialize(0,iface)
    client=None
    if allow_motion:
        client=SportClient();client.SetTimeout(.18);client.Init()
    rclpy.init(args=[]);node=rclpy.create_node('go2_real_follow_guard')
    sensor={'state_ok':False,'clearance':-1.};last_stamp={};baseline=None;fault=None;recent_clouds=deque()
    R=rotation(-2.925655815,-.116106845,-.986111027)
    offset=np.array([.28945,0.,-.046825],np.float32)
    def fresh(key,stamp):
        if not math.isfinite(stamp) or stamp<=last_stamp.get(key,-math.inf):return False
        last_stamp[key]=stamp;return True
    def sport(m):
        nonlocal baseline,fault
        st=m.stamp.sec+m.stamp.nanosec*1e-9
        if not fresh('sport',st):return
        now=time.monotonic();sensor['sport_time']=now
        marker=(int(m.mode),int(m.error_code))
        if baseline is None:baseline=marker
        if marker!=baseline:fault='firmware_state_changed'
        if marker!=(0,100):fault='unexpected_firmware_marker'
        position=[float(x) for x in m.position];velocity=[float(x) for x in m.velocity]
        sensor.update(marker=marker,position=position,velocity=velocity,yaw=float(m.imu_state.rpy[2]))
    def low(m):
        nonlocal fault
        # LowState has no source timestamp: use strictly changing tick counter.
        if not fresh('low',float(m.tick)):return
        sensor['low_time']=time.monotonic()
        r,p,y=map(float,m.imu_state.rpy);soc=int(m.bms_state.soc)
        sensor.update(roll=r,pitch=p,soc=soc)
        if not all(math.isfinite(x) for x in (r,p,y)) or max(abs(r),abs(p))>.35:fault='unsafe_tilt'
        if soc<20:fault='low_battery'
    def cloud(m):
        nonlocal fault
        st=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if not fresh('cloud',st):return
        try:
            xyz,_=extract_pointcloud2_xyz_intensity(m)
            pts=xyz@R.T+offset
            pts=pts[np.isfinite(pts).all(axis=1)]
            # Body-centred z; floor is approximately -body_height. Check alignment.
            if len(pts)<100:return
            bins,edges=np.histogram(pts[:,2],bins=np.arange(-.8,.3,.025));i=int(bins.argmax());floor=float((edges[i]+edges[i+1])/2)
            if not -.55<floor<-.18:
                sensor['cloud_alignment']='invalid_floor';return
            sensor['cloud_alignment']='floor_consistent'
            body=(abs(pts[:,0])<.46)&(abs(pts[:,1])<.31)
            obs=pts[(pts[:,2]>-.16)&(pts[:,2]<1.10)&~body]
            front=obs[(obs[:,0]>0)&(abs(obs[:,1])<.48)]
            side=obs[(abs(obs[:,0])<.48)&(abs(obs[:,1])>.31)]
            clearance=float(np.min(front[:,0])) if len(front) else 10.
            if len(side) and np.min(abs(side[:,1]))<.40:clearance=0.
            now=time.monotonic();sensor['cloud_time']=now;sensor['clearance']=clearance
            # Bounded accumulation of sparse L1 returns in a fixed world frame.
            pose=sensor.get('position');yaw=sensor.get('yaw')
            if pose is None or yaw is None:return
            planar=rotation(0.,0.,yaw);position=np.array(pose,dtype=np.float32)
            recent_clouds.append((now,pts[~body]@planar.T+position))
            while recent_clouds and now-recent_clouds[0][0]>.20:recent_clouds.popleft()
            combined=(np.concatenate([item[1] for item in recent_clouds])-position)@planar
            packet=(now,combined.tolist())
            try:
                while not cloud_q.empty():cloud_q.get_nowait()
                cloud_q.put_nowait(packet)
            except Exception:pass
        except Exception as e:sensor['cloud_error']=str(e)
    qos=rclpy.qos.qos_profile_sensor_data
    node.create_subscription(SportModeState,'/lf/sportmodestate',sport,qos)
    node.create_subscription(LowState,'/lowstate',low,qos)
    node.create_subscription(PointCloud2,'/utlidar/cloud',cloud,qos)
    moving=False;was_armed=False;fault_request=0.;last_command=(0.,0.);last_loop=time.monotonic();last_log=0.;last_fault_reason=None
    log=open(Path(run)/'guard.jsonl','w',buffering=1)
    def stop():
        nonlocal moving,last_command
        if client:
            try:client.Move(0.,0.,0.);client.StopMove()
            except Exception:pass
        moving=False;last_command=(0.,0.)
    try:
        while not exit_event.is_set():
            rclpy.spin_once(node,timeout_sec=.005)
            now=time.monotonic()
            if now-last_loop<.045:continue
            dt=min(.1,now-last_loop);last_loop=now
            req=dict(shared.get('request',{}));arm=bool(req.get('armed'))
            sensor['state_ok']=bool(baseline==(0,100) and fault is None and 'low_time' in sensor)
            if arm and req.get('arm_sequence',0)<=fault_request:
                req['armed']=False
            v,w,reason=command_gate(now,req,sensor)
            if reason!='follow' and arm:
                fault_request=max(fault_request,req.get('arm_sequence',0))
                if reason!='disarmed':last_fault_reason=reason
            if reason=='follow':
                v=min(v,last_command[0]+.15*dt);w=max(last_command[1]-.4*dt,min(last_command[1]+.4*dt,w))
            if client and reason=='follow' and (v!=0. or w!=0.):
                code=client.Move(v,0.,w)
                if code!=0:fault='sport_transport_error';stop()
                else:moving=True;last_command=(v,w)
            elif moving or (was_armed and not arm):stop()
            was_armed=arm
            status={**sensor,'reason':reason,'guard_fault':fault,'fault_sequence':fault_request,'command':[v,w],'hardware_motion_enabled':allow_motion,'moving':moving,'last_fault_reason':last_fault_reason}
            shared['status']=status
            if now-last_log>.1:log.write(json.dumps({'time':now,**status})+chr(10));last_log=now
    finally:
        if moving or was_armed:stop()
        log.close();node.destroy_node();rclpy.try_shutdown()


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--interface',default='ens33');a.add_argument('--allow-motion',action='store_true')
    a.add_argument('--duration',type=float,default=900.)
    args=a.parse_args()
    if not math.isfinite(args.duration) or args.duration<=0:a.error('positive duration required')
    lock=open('/tmp/go2-real-follow.lock','w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise SystemExit('Real follower already running')
    if Path('/sys/class/net/'+args.interface+'/carrier').read_text().strip()!='1':raise SystemExit('Robot Ethernet disconnected')
    run=Path.home()/'go2_p2_ws/real_runs'/time.strftime('%Y%m%d_%H%M%S');run.mkdir(parents=True)
    (run/'profile.json').write_text(json.dumps({'interface':args.interface,'allow_motion':args.allow_motion,'max_v':.1,'max_w':.2,'follow_distance':1.8,'nominal_camera_hfov_deg':100.,'lidar_calibration':'existing go2w_real_slam_params.yaml','state_marker':[0,100],'operator_confirmed_normal_remote_control':True},indent=2))
    manager=mp.Manager();shared=manager.dict();cloud_q=mp.Queue(maxsize=1);done=mp.Event()
    ctx={'frame':None,'at':0.,'seq':0,'error':None};camera_stop=threading.Event()
    def camera():
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.go2.video.video_client import VideoClient
        ChannelFactoryInitialize(0,args.interface);client=VideoClient();client.SetTimeout(.5);client.Init()
        while not camera_stop.is_set():
            before=time.monotonic()
            try:
                code,data=client.GetImageSample()
                if code!=0:ctx['error']='camera_rpc_'+str(code);continue
                frame=cv2.imdecode(np.frombuffer(bytes(data),np.uint8),cv2.IMREAD_COLOR)
                if frame is not None:
                    ctx.update(frame=cv2.resize(frame,(960,540)),at=before,seq=ctx['seq']+1,error=None)
            except Exception as e:ctx['error']=str(e)
    worker=mp.Process(target=actuator,args=(shared,cloud_q,done,str(run),args.interface,args.allow_motion));worker.start()
    threading.Thread(target=camera,daemon=True).start()
    from ultralytics import YOLO
    model=YOLO(str(Path.home()/'go2_tracking_assets/yolov8n.pt'))
    window='Go2 REAL person following | click person then S'
    cv2.namedWindow(window,cv2.WINDOW_NORMAL);cv2.resizeWindow(window,960,750)
    click=[None]
    control_file=Path.home()/'go2_real_follow/start_selected.json'
    cv2.setMouseCallback(window,lambda event,x,y,flags,param:click.__setitem__(0,(x,y)) if event==cv2.EVENT_LBUTTONDOWN else None)
    selected=None;armed=False;arm_sequence=0;seen_seq=-1;detections=[];target=None;pts=None;cloud_at=0.;last_infer=0.;start=time.monotonic();last_save=0.;last_print=0.;reacquire=0;missing_since=None;pause_reason=None;last_start_key=0.;summary={'motion_authorized':args.allow_motion,'max_observed_speed_mps':0.,'selected_ids':[]}
    Rcam=rotation(0,-.24,0)@rotation(-math.pi/2,0,-math.pi/2);tcam=np.array([.32715,-.00003,.04297],np.float32)
    def target_range(box,now):
        if pts is None or now-cloud_at>.25:return None
        optical=(pts-tcam)@Rcam
        valid=optical[:,2]>.25;optical=optical[valid];base=pts[valid]
        fx=960/(2*math.tan(math.radians(100)/2));u=fx*optical[:,0]/optical[:,2]+480;v=fx*optical[:,1]/optical[:,2]+270
        x1,y1,x2,y2=box;cx=(x1+x2)/2;cy=(y1+y2)/2;bw=x2-x1;bh=y2-y1
        keep=(abs(u-cx)<bw*.28)&(abs(v-cy)<bh*.35)&(base[:,0]>.3)&(base[:,2]>-.15)&(base[:,2]<1.7)
        measured=base[keep]
        if len(measured)<5:return None
        ranges=np.hypot(measured[:,0],measured[:,1]);order=np.argsort(ranges);measured=measured[order];ranges=ranges[order]
        splits=np.split(np.arange(len(ranges)),np.where(np.diff(ranges)>.3)[0]+1)
        groups=[g for g in splits if len(g)>=5]
        if not groups:return None
        g=groups[0];p=np.median(measured[g],axis=0);d=float(math.hypot(p[0],p[1]));b=float(math.atan2(p[1],p[0]))
        image_bearing=-math.atan((cx-480)/fx)
        if abs(b-image_bearing)>.20:return None
        return (d,b,len(g))
    signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        while time.monotonic()-start<args.duration:
            now=time.monotonic();status=dict(shared.get('status',{}))
            if not worker.is_alive():raise RuntimeError('Hardware guard exited')
            if armed and status.get('fault_sequence',0)>=arm_sequence:
                armed=False;pause_reason=status.get('last_fault_reason') or 'safety_stop'
            frame=ctx['frame'];target=None
            try:
                while True:cloud_at,data=cloud_q.get_nowait();pts=np.array(data,dtype=np.float32)
            except Exception:pass
            if frame is not None and ctx['seq']!=seen_seq and now-ctx['at']<.25:
                seen_seq=ctx['seq'];capture_at=ctx['at']
                result=model.track(frame,persist=True,tracker=str(Path.home()/'go2_p2/go2_perception/config/bytetrack_go2.yaml'),imgsz=416,device='cpu',classes=[0],conf=.4,verbose=False)[0]
                detections=[]
                if result.boxes.id is not None:
                    detections=[(int(ident),box.tolist(),float(conf)) for ident,box,conf in zip(result.boxes.id.cpu(),result.boxes.xyxy.cpu(),result.boxes.conf.cpu())]
                last_infer=capture_at
                if selected is not None:
                    matches=[x for x in detections if x[0]==selected]
                    if len(matches)==1:target=target_range(matches[0][1],time.monotonic())
                if selected is not None and target is None:
                    reacquire=0
                    if missing_since is None:missing_since=time.monotonic()
                    pause_reason='waiting_for_target_range'
                elif target is not None:
                    if missing_since is not None and time.monotonic()-missing_since>.20:
                        armed=False;pause_reason='target_range_timeout'
                    elif missing_since is not None:
                        pause_reason=None
                    missing_since=None;reacquire+=1
            elif frame is not None and now-last_infer<.25 and selected is not None:
                matches=[x for x in detections if x[0]==selected]
                if len(matches)==1:target=target_range(matches[0][1],now)
            if click[0] is not None:
                point=click[0];click[0]=None
                matches=[x for x in detections if x[1][0]<=point[0]<=x[1][2] and x[1][1]<=point[1]<=x[1][3]]
                armed=False;selected=min(matches,key=lambda x:(x[1][2]-x[1][0])*(x[1][3]-x[1][1]))[0] if matches else None;reacquire=0
                if selected:summary['selected_ids'].append(selected)
            if target is None and armed:
                if missing_since is None:missing_since=time.monotonic()
                if time.monotonic()-missing_since>.20:armed=False;pause_reason='target_range_timeout'
            vx=wz=0.
            if target:
                d,b,npoints=target
                vx=min(.1,max(0.,.35*(d-1.8))) if abs(b)<.25 else 0.
                wz=max(-.2,min(.2,1.0*b)) if abs(b)>.06 else 0.
            request={'armed':bool(armed and target is not None),'arm_sequence':arm_sequence,'heartbeat':time.monotonic(),'vision_time':last_infer,'distance':target[0] if target else 0.,'bearing':target[1] if target else 0.,'vx':vx,'wz':wz}
            shared['request']=request
            canvas=np.zeros((750,960,3),np.uint8)
            if frame is not None:
                canvas[:540]=frame
                for ident,box,confidence in detections:
                    x1,y1,x2,y2=map(int,box);color=(0,255,0) if ident==selected else (0,190,255)
                    cv2.rectangle(canvas,(x1,y1),(x2,y2),color,2);cv2.putText(canvas,'ID %s %.2f'%(ident,confidence),(x1,max(20,y1-5)),cv2.FONT_HERSHEY_SIMPLEX,.6,color,2)
            def text(s,y,color=(230,230,230)):cv2.putText(canvas,s,(15,y),cv2.FONT_HERSHEY_SIMPLEX,.58,color,1,cv2.LINE_AA)
            text(('FOLLOW' if armed and target else ('PAUSED - target range missing' if armed else 'STOPPED / select target and S'))+' | '+(pause_reason or status.get('reason','connecting')),573,(0,255,0) if armed else (0,220,255))
            text('Selected ID %s | LiDAR range %s | points %s'%(selected,'%.2fm'%target[0] if target else 'unavailable',target[2] if target else 0),605)
            text('Front clearance %.2fm | state %s | camera age %.0fms'%(status.get('clearance',-1),status.get('marker'),1000*(time.monotonic()-ctx['at'])),636)
            text('SPACE/E STOP | S start | Q quit | max .10m/s .20rad/s',669,(0,220,255))
            text('Nominal camera geometry + measured LiDAR. Choose one unobstructed person.',701)
            text('Power %s%% | %s'%(status.get('soc','?'),ctx['error'] or status.get('guard_fault') or 'Live input'),733)
            cv2.imshow(window,canvas);key=cv2.waitKey(1)&255
            if key in (ord('q'),27):break
            if key in (32,ord('e'),ord('E')):armed=False
            external_start=False
            if control_file.exists():
                try:
                    request=json.loads(control_file.read_text());control_file.unlink()
                    external_start=(request.get('target_id')==selected and 0<=time.time()-request.get('time',0)<3.)
                except (OSError,ValueError):pass
            start_key = key in (ord('s'),ord('S'))
            fresh_key = start_key and time.monotonic()-last_start_key>.75
            if start_key:last_start_key=time.monotonic()
            if (fresh_key or external_start) and not armed and target and reacquire>=3 and status.get('state_ok') and status.get('clearance',0)>.65:
                arm_sequence=max(arm_sequence+1,status.get('fault_sequence',0)+1);armed=True;pause_reason=None;missing_since=None
            if cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:break
            if now-last_save>1:
                cv2.imwrite(str(run/'preview.jpg'),canvas);last_save=now
                (Path.home()/'go2_real_follow/current.json').write_text(json.dumps({'time':time.time(),'selected':selected,'target':target,'confirmed_frames':reacquire,'armed':armed,'pause_reason':pause_reason,'status':status}))
            if status.get('velocity'):summary['max_observed_speed_mps']=max(summary['max_observed_speed_mps'],float(np.linalg.norm(status['velocity'][:2])))
            if now-last_print>5:print(json.dumps({'armed':armed,'selected':selected,'target':target,'status':status}),flush=True);last_print=now
            time.sleep(.005)
    except KeyboardInterrupt:pass
    finally:
        shared['request']={'armed':False,'heartbeat':time.monotonic()};time.sleep(.15);done.set();worker.join(timeout=3)
        if worker.is_alive():print('Guard still shutting down',flush=True);worker.join(timeout=2)
        camera_stop.set();cv2.destroyAllWindows();summary['elapsed_s']=time.monotonic()-start
        (run/'summary.json').write_text(json.dumps(summary,indent=2));print('STOPPED. Evidence:',run,flush=True)


if __name__=='__main__':
    mp.set_start_method('spawn');main()
