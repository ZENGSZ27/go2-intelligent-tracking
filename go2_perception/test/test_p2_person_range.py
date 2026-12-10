"""V1 detector -> P2 RGB-only adapter; isolated ROS graph for integration tests."""
import math
import time
import uuid

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from go2_interfaces.msg import TargetArray, TargetState
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from tf2_ros import StaticTransformBroadcaster

from go2_perception.p2_vision import Camera, transform_point
from go2_perception.p2_person_range_node import PersonRange, estimate_person, select_person, valid_fused_target

K=(300.,0.,320.,0.,300.,240.,0.,0.,1.)
C=Camera(640,480,K)
Q=(-.5,.5,-.5,.5)  # optical -> base with level camera


def detection(i):
    d=TargetState()
    d.target_id=i
    d.class_name='person'
    d.tracking_status=TargetState.STATUS_TRACKING
    d.confidence=.83
    d.bbox=[300.,155.,340.,325.]
    # Provide a deliberately incorrect upstream range. P2 must ignore it.
    d.distance=99.
    d.distance_valid=True
    return d


def test_only_exact_detector_id_reacquired():
    a,b=detection(11),detection(12)
    assert select_person([a,b],-1) is None
    assert select_person([a,b],11) is a
    assert select_person([b],11) is None
    assert select_person([a,a],11) is None
    a.tracking_status=TargetState.STATUS_LOST
    assert select_person([a],11) is None


@pytest.mark.parametrize('pitch', [0.,-.24,.18])
def test_known_upright_height_at_pitch(pitch):
    # Product of base pitch and camera zero-pitch orientation.
    v=np.array(Q[:3])
    axis=np.array([0.,math.sin(pitch/2),0.])
    w=math.cos(pitch/2)
    q=tuple(w*v+Q[3]*axis+np.cross(axis,v))+(w*Q[3]-axis.dot(v),)
    up=np.array(transform_point((0,0,1),(0,0,0),(-q[0],-q[1],-q[2],q[3])))
    mid=np.array([0.,0.,3.])
    head,foot=mid+.85*up,mid-.85*up
    top=240+300*head[1]/head[2]
    bottom=240+300*foot[1]/foot[2]
    assert estimate_person((300.,top,340.,bottom),C,1.70,q) == pytest.approx(mid)


def test_no_partial_or_uncalibrated_measurement():
    assert estimate_person([100,0,140,200],C,1.7,Q) is None
    for bb in ([0.1,25.,138.,360.], [280.,25.,639.,360.], [240.,80.,420.,479.], [100.,60.,140.,65.]):
        assert estimate_person(bb,C,1.7,Q) is None
    assert estimate_person([100,60,140,float('nan')],C,1.7,Q) is None
    assert estimate_person([100,30,140,200],Camera(640,480,(0.,)*9),1.7,Q) is None


def test_real_ros_topics_preserve_stamp_and_identity():
    # Never inject fixture detections, TF, or targets into an active demo graph.
    prefix = '/p2_test_' + uuid.uuid4().hex
    args = ['--ros-args']
    for topic in ('/tf', '/tf_static', '/camera/camera_info', '/perception/detections',
                  '/p2/target', '/p2/optical_point', '/p2/optical_depth_m'):
        args.extend(['-r', topic + ':=' + prefix + topic])
    rclpy.init(args=args)
    node=PersonRange()
    probe=Node('p2_vision_probe_'+uuid.uuid4().hex[:8])
    exe=SingleThreadedExecutor()
    exe.add_node(node)
    exe.add_node(probe)
    out=[]
    sub=probe.create_subscription(TargetState,'/p2/target',lambda m:out.append(m),10)
    info_pub=probe.create_publisher(CameraInfo,'/camera/camera_info',qos_profile_sensor_data)
    det_pub=probe.create_publisher(TargetArray,'/perception/detections',5)
    tf_pub=StaticTransformBroadcaster(probe)
    tr=TransformStamped()
    tr.header.frame_id='base_footprint'
    tr.child_frame_id='probe_camera_optical'
    tr.header.stamp=probe.get_clock().now().to_msg()
    tr.transform.rotation.x,tr.transform.rotation.y,tr.transform.rotation.z,tr.transform.rotation.w=Q
    tf_pub.sendTransform(tr)
    def emit(ids):
        now=probe.get_clock().now().to_msg()
        ci=CameraInfo()
        ci.width,ci.height=640,480
        ci.header.stamp,ci.header.frame_id=now,'probe_camera_optical'
        ci.k=list(K)
        ci.distortion_model='plumb_bob'
        info_pub.publish(ci)
        arr=TargetArray()
        arr.header=ci.header
        arr.targets=[detection(i) for i in ids]
        det_pub.publish(arr)
        return now
    try:
        # Discovery is asynchronous. Qualify outputs by matching the original stamp.
        for ids, expected in [([11],11),([12],-1),([11],11),([],-1)]:
            found=None
            end=time.monotonic()+5.
            while found is None and time.monotonic()<end:
                s=emit(ids)
                for _ in range(30):
                    exe.spin_once(timeout_sec=.005)
                found=next((x for x in reversed(out) if x.header.stamp==s and x.target_id==expected),None)
            assert found is not None
            if expected>0:
                assert found.distance_valid
                assert found.distance==pytest.approx(3.)
            else:
                assert not found.distance_valid
        assert not node.set_parameters([Parameter('selected_target_id', value=0)])[0].successful
        assert node.lock==11
        assert node.set_parameters([Parameter('selected_target_id',value=12)])[0].successful
        assert node.lock==12
        assert node.set_parameters([Parameter('selected_target_id',value=-1)])[0].successful
        assert node.lock==-1
    finally:
        probe.destroy_subscription(sub)
        exe.shutdown()
        probe.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def test_v1_fusion_rejects_wrong_snapshot_or_invalid_range():
    target = detection(4)
    target.header.frame_id = 'base_footprint'
    target.header.stamp.sec = 42
    target.distance_valid = True
    target.distance = 2.2
    target.position_3d.x = 2.2
    assert valid_fused_target(target, 'base_footprint', target.header.stamp)
    assert not valid_fused_target(target, 'odom', target.header.stamp)
    stamp = type(target.header.stamp)(sec=41)
    assert not valid_fused_target(target, 'base_footprint', stamp)
    target.distance_valid = False
    assert not valid_fused_target(target, 'base_footprint', target.header.stamp)
