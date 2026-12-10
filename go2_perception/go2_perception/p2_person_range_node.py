"""Select the V1 canonical person ID and expose fused or monocular range.

The detector's published (canonical) ID is retained; never relabel a new ID as
the old subject. Requires an upright subject, known physical height and fully
visible head/feet. Bent postures, partial occlusions and loose boxes bias range.
The monocular mode does not use fusion, lidar, model pose, or truth.
"""
from collections import deque
import math
import time

import cv2
from geometry_msgs.msg import PointStamped
from go2_interfaces.msg import TargetArray, TargetState
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener

from .p2_vision import Camera, transform_point


def select_person(targets, selected_id):
    people = [t for t in targets if t.class_name == 'person' and t.target_id > 0
              and t.tracking_status == TargetState.STATUS_TRACKING
              and math.isfinite(t.confidence) and 0 < t.confidence <= 1]
    matches = people if selected_id == -1 else [t for t in people if t.target_id == selected_id]
    return matches[0] if len(matches) == 1 else None


def valid_fused_target(target, base_frame, source_stamp):
    if target is None or not target.distance_valid or target.header.frame_id != base_frame:
        return False
    p = target.position_3d
    return (target.header.stamp == source_stamp
            and target.distance > 0 and p.x > 0
            and all(math.isfinite(x) for x in (target.distance, target.bearing, p.x, p.y, p.z)))



def estimate_person(bbox, camera, height, q):
    """Solve height using two pinhole rays and known gravity-up, including camera pitch.

    In optical coordinates, head = foot + H*up. With normalized ray coords y=v,
    y_top*(Z_foot + H*up_z) - y_bottom*Z_foot = H*up_y. Returns body midpoint.
    Modest roll/off-centre poses only; an axis-aligned detector box does not encode
    anatomical keypoints. These remain measurable error sources, not ground truth.
    """
    if not math.isfinite(height) or not .3 <= height <= 3.0 or not camera.validate(
            (camera.height, camera.width)):
        return None
    box = np.asarray(bbox, dtype=np.float64)
    if box.shape != (4,) or not np.isfinite(box).all():
        return None
    x1, y1, x2, y2 = box
    if (x1 < 2 or y1 < 2 or x2 > camera.width - 2 or y2 > camera.height - 2
            or x2-x1 < 4 or y2-y1 < 12 or not .09 <= (x2-x1)/(y2-y1) <= 1.25):
        return None
    u = (x1+x2)/2
    rays = cv2.undistortPoints(np.array([[[u,y1]], [[u,y2]]], dtype=np.float64),
                               np.asarray(camera.k).reshape(3,3).astype(np.float64),
                               np.asarray(camera.d, dtype=np.float64) if camera.d else None).reshape(2, 2)
    # The inverse quaternion expresses the upright base axis in the optical frame.
    up = transform_point((0,0,1), (0,0,0), (-q[0],-q[1],-q[2],q[3]))
    dy = rays[1,1]-rays[0,1]
    if not np.isfinite(rays).all() or dy < 1e-4 or abs(up[0]) > .3 or up[1] > -.5:
        return None
    z_foot = height * (rays[0,1]*up[2]-up[1]) / dy
    z_head = z_foot + height * up[2]
    if not (math.isfinite(z_head + z_foot) and min(z_head,z_foot) > 0):
        return None
    return tuple(float(i) for i in ((rays[0,0]*z_head + rays[1,0]*z_foot)/2,
                                    (rays[0,1]*z_head + rays[1,1]*z_foot)/2,
                                    (z_head+z_foot)/2))


class PersonRange(Node):
    def __init__(self):
        super().__init__('p2_person_range')
        def prm(k, v):
            return self.declare_parameter(k,v).value
        self.base = prm('base_frame','base_footprint')
        self.mode = prm('range_mode','monocular')
        if self.mode not in ('monocular', 'v1_fusion'):
            raise ValueError('range_mode must be monocular or v1_fusion')
        self.height = prm('target_height_m',1.70)
        self.lock = prm('selected_target_id',-1)
        if self.lock != -1 and self.lock < 1 or not .3 <= self.height <= 3.:
            raise ValueError('invalid selected_target_id or target_height_m')
        self.last_ns = -1
        self.cam = None
        self.cam_frame = ''
        self.cam_ns = -1
        self.queue = deque()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self)
        self.out = self.create_publisher(TargetState,prm('target_topic','/p2/target'),10)
        self.point_out = self.create_publisher(PointStamped,'/p2/optical_point',10)
        self.z_out = self.create_publisher(Float32,'/p2/optical_depth_m',10)
        self.create_subscription(CameraInfo,prm('camera_info_topic','/camera/camera_info'),self.info,
                                 qos_profile_sensor_data)
        input_topic = '/fusion/fused_detections' if self.mode == 'v1_fusion' else '/perception/detections'
        self.create_subscription(TargetArray,prm('detections_topic',input_topic),self.arrival,5)
        self.create_timer(.01,self.drain,clock=Clock(clock_type=ClockType.STEADY_TIME))

        self.add_on_set_parameters_callback(self.on_params)

    def on_params(self, changes):
        """Explicit operator retarget; never select a replacement merely due to loss."""
        new_lock = None
        for item in changes:
            if item.name == 'selected_target_id':
                if item.type_ != Parameter.Type.INTEGER or (item.value != -1 and item.value <= 0):
                    return SetParametersResult(successful=False, reason='use -1 or a positive target ID')
                new_lock = item.value
            elif item.name in ('base_frame','target_height_m','target_topic','detections_topic','camera_info_topic','range_mode'):
                return SetParametersResult(successful=False, reason='restart node to change setup parameters')
        if new_lock is not None:
            self.queue.clear()
            self.lock = new_lock
        return SetParametersResult(successful=True)

    def info(self,msg):
        self.cam = None
        if (not msg.header.frame_id or msg.binning_x > 1 or msg.binning_y > 1 or msg.roi.x_offset
                or msg.roi.y_offset or msg.roi.width not in (0,msg.width)
                or msg.roi.height not in (0,msg.height)):
            return
        self.cam = Camera(msg.width,msg.height,tuple(msg.k),tuple(msg.d),msg.distortion_model)
        self.cam_frame = msg.header.frame_id
        self.cam_ns = Time.from_msg(msg.header.stamp).nanoseconds

    def arrival(self,arr):
        stamp = Time.from_msg(arr.header.stamp).nanoseconds
        if stamp <= self.last_ns or stamp <= 0:
            return
        self.last_ns = stamp
        if self.mode == 'v1_fusion':
            self.forward_fusion(arr)
            return
        if len(self.queue) >= 4:
            obsolete, _ = self.queue.popleft()
            self.publish(obsolete,None,None,None)
        self.queue.append((arr,time.monotonic()))
        self.drain()

    def forward_fusion(self, arr):
        target = select_person(arr.targets, self.lock)
        if arr.header.frame_id != self.base or not valid_fused_target(target, self.base, arr.header.stamp):
            self.publish(arr, None, None, None)
            return
        if self.lock == -1:
            self.lock = target.target_id
        # Copy V1's original range, bearing, velocity and measurement stamp unchanged.
        self.out.publish(target)

        # Only recorder geometry uses TF; never require it to forward the valid V1 estimate.
        if self.cam_frame:
            try:
                tf = self.buffer.lookup_transform(self.cam_frame, self.base,
                                                  Time.from_msg(arr.header.stamp)).transform
                q, v, p = tf.rotation, tf.translation, target.position_3d
                opt = transform_point((p.x,p.y,p.z), (v.x,v.y,v.z), (q.x,q.y,q.z,q.w))
                if opt[2] > 0:
                    point = PointStamped()
                    point.header.stamp = arr.header.stamp
                    point.header.frame_id = self.cam_frame
                    point.point.x, point.point.y, point.point.z = opt
                    self.point_out.publish(point)
                    self.z_out.publish(Float32(data=opt[2]))
            except (TransformException, ValueError):
                pass

    def drain(self):
        while self.queue:
            arr, at = self.queue[0]
            t = select_person(arr.targets,self.lock)
            st = Time.from_msg(arr.header.stamp)
            tf = None
            if (t is not None and self.cam and self.cam_frame == arr.header.frame_id
                    and abs(self.cam_ns - st.nanoseconds) <= 300000000):
                try:
                    tf = self.buffer.lookup_transform(self.base,arr.header.frame_id,st).transform
                except TransformException:
                    pass
            if tf is None and t is not None and time.monotonic()-at < .10:
                break
            self.queue.popleft()
            opt = base_p = None
            if tf is not None:
                try:
                    q,tv = tf.rotation,tf.translation
                    quat = (q.x,q.y,q.z,q.w)
                    opt = estimate_person(t.bbox,self.cam,self.height,quat)
                    if opt is not None:
                        base_p = transform_point(opt,(tv.x,tv.y,tv.z),quat)
                        if base_p[0] <= 0:
                            opt = base_p = None
                except (cv2.error,ValueError,OverflowError):
                    opt = base_p = None
            if base_p is not None and self.lock == -1:
                self.lock = t.target_id
            self.publish(arr,t,opt,base_p)

    def publish(self,arr,det,opt,p):
        msg=TargetState()
        msg.header.stamp=arr.header.stamp
        msg.header.frame_id=self.base
        msg.class_name='person'
        msg.target_id=-1
        msg.tracking_status=TargetState.STATUS_LOST
        point=PointStamped()
        point.header=arr.header
        point.point.x,point.point.y,point.point.z=opt if opt else (math.nan,)*3
        if p:
            msg.target_id=det.target_id
            msg.confidence=det.confidence
            msg.bbox=det.bbox
            msg.center_x=det.center_x
            msg.center_y=det.center_y
            msg.reid_similarity=det.reid_similarity
            msg.distance_valid=True
            msg.tracking_status=TargetState.STATUS_TRACKING
            msg.distance=math.hypot(p[0],p[1])
            msg.bearing=math.atan2(p[1],p[0])
            msg.position_3d.x,msg.position_3d.y,msg.position_3d.z=p
        self.out.publish(msg)
        self.point_out.publish(point)
        self.z_out.publish(Float32(data=point.point.z))


def main(args=None):
    rclpy.init(args=args)
    node=PersonRange()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
