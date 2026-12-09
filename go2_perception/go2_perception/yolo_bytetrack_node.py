"""ROS 2 YOLOv8n + ByteTrack + Appearance ReID perception node."""

from collections import Counter, deque
import math
import os
import threading
import time
from typing import Optional

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from go2_interfaces.msg import BehaviorState, TargetArray, TargetState
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

from go2_perception.frame_motion_context import (FrameMotionContext, OpticalTransform, MAX_CLOUD_BYTES,
                                               MAX_CLOUD_POINTS, select_cloud, unpack_xyz, transform_xyz)
from go2_perception.identity_motion_guard import MotionLimits
from go2_perception.frame_buffer import LatestFrameBuffer, PerformanceTracker
from go2_perception.geometry import CameraIntrinsics, intrinsics_from_camera_info
from go2_perception.image_codec import bgr_to_ros_image, draw_debug_overlay, ros_image_to_bgr
from go2_perception.reid_extractor import ReIDConfig
from go2_perception.tracker_backend import PerceptionConfig, PerceptionPipeline, build_target_array_msg


def _resolve_package_path(raw_path: str) -> str:
    expanded = os.path.expanduser(str(raw_path))
    if os.path.isabs(expanded) or os.path.exists(expanded):
        return expanded
    try:
        pkg_share = get_package_share_directory('go2_perception')
        candidate = os.path.join(pkg_share, expanded)
        if os.path.exists(candidate):
            return candidate
    except PackageNotFoundError:
        pass
    return expanded


class YoloByteTrackNode(Node):
    """Subscribes to /camera/image_raw, runs YOLOv8n + ByteTrack + ReID, publishes /perception/detections."""

    def __init__(self) -> None:
        super().__init__('yolo_bytetrack_node')

        self._declare_parameters()
        self._load_runtime_settings()

        self._frame_buffer = LatestFrameBuffer()
        self._perf = PerformanceTracker(window_size=30)
        self._state_lock = threading.Lock()
        self._lock_generation = 0
        self._unlock_generation = 0
        self._worker_unlock_generation = 0
        self._last_behavior_ns = -1
        self._clouds = deque(maxlen=4)
        self._cloud_stats = Counter()
        self._calibrated_frame = ''
        if self._motion_enabled:
            from tf2_ros import Buffer, TransformListener
            self._motion_tf = Buffer()
            self._motion_listener = TransformListener(self._motion_tf, self)
        self._intrinsics: Optional[CameraIntrinsics] = None
        self._locked_target_id: Optional[int] = None
        self._last_debug_pub_mono = 0.0
        self._last_stats_log_mono = time.monotonic()
        self._expired_result_count = 0

        self.pipeline = PerceptionPipeline(self._cfg, logger=self.get_logger())

        # SensorDataQoS-compatible depth=1 BEST_EFFORT subscription so queue never backs up
        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        detections_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        debug_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        behavior_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._det_pub = self.create_publisher(TargetArray, self._detections_topic, detections_qos)
        self._debug_pub = (
            self.create_publisher(Image, self._debug_image_topic, debug_qos)
            if self._publish_debug_image
            else None
        )

        if self._lidar_corroboration:
            self.create_subscription(PointCloud2, self._lidar_topic, self._on_cloud, image_qos)
        self.create_subscription(Image, self._image_topic, self._on_image, image_qos)
        self.create_subscription(CameraInfo, self._camera_info_topic, self._on_camera_info, qos_profile_sensor_data)
        self.create_subscription(BehaviorState, self._behavior_state_topic, self._on_behavior_state, behavior_qos)

        self._stop_event = threading.Event()
        self._worker = threading.Thread(target=self._inference_loop, name='yolo_worker', daemon=True)
        self._worker.start()

        self.get_logger().info(
            f'go2_perception ready | backend={self.pipeline.backend.backend_name} '
            f'device={self.pipeline.backend.active_device} classes={self._cfg.target_classes} '
            f'conf>={self._cfg.conf_thresh:.2f} reid={self._cfg.reid.enabled}'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('behavior_state_topic', '/behavior/state')
        self.declare_parameter('detections_topic', '/perception/detections')
        self.declare_parameter('debug_image_topic', '/perception/debug_image')

        self.declare_parameter('backend', 'pytorch')
        self.declare_parameter('model_path', '~/go2_tracking_assets/yolov8n.pt')
        self.declare_parameter('device', 'cuda:0')
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('use_half', False)
        self.declare_parameter('warmup_on_start', True)
        self.declare_parameter('allow_mock_fallback', False)

        self.declare_parameter('target_classes', ['person'])
        self.declare_parameter('conf_thresh', 0.35)
        self.declare_parameter('low_conf_thresh', 0.15)
        self.declare_parameter('iou_thresh', 0.45)
        self.declare_parameter('tracker_config', 'config/bytetrack_go2.yaml')
        self.declare_parameter('use_ultralytics_tracker', True)
        self.declare_parameter('short_gap_reassociation_sec', 0.0)
        self.declare_parameter('enable_padded_redetection', False)
        self.declare_parameter('track_high_thresh', 0.45)
        self.declare_parameter('track_low_thresh', 0.15)
        self.declare_parameter('new_track_thresh', 0.50)
        self.declare_parameter('track_buffer', 75)
        self.declare_parameter('match_thresh', 0.88)

        self.declare_parameter('default_width', 1280)
        self.declare_parameter('default_height', 720)
        self.declare_parameter('default_hfov_rad', 1.7453)
        self.declare_parameter('max_frame_age_sec', 0.35)

        self.declare_parameter('reid_motion_lidar_corroboration_enabled', False)
        self.declare_parameter('reid_motion_lidar_topic', '/lidar/points')
        self.declare_parameter('reid_motion_guard_enabled', False)
        self.declare_parameter('reid_motion_max_target_speed_mps', 1.5)
        self.declare_parameter('reid_motion_world_frame', 'odom')
        self.declare_parameter('reid_motion_optical_frame', 'camera_optical_frame')
        self.declare_parameter('reid_enabled', True)
        self.declare_parameter('reid_resize_width', 48)
        self.declare_parameter('reid_resize_height', 96)
        self.declare_parameter('reid_num_stripes', 3)
        self.declare_parameter('reid_hsv_weight', 0.72)
        self.declare_parameter('reid_spatial_weight', 0.20)
        self.declare_parameter('reid_aspect_weight', 0.08)
        self.declare_parameter('reid_inner_margin_ratio', 0.14)
        self.declare_parameter('reid_ema_alpha', 0.15)
        self.declare_parameter('reid_ema_gate_thresh', 0.78)
        self.declare_parameter('reid_reacquire_thresh', 0.72)
        self.declare_parameter('reid_identity_verify_thresh', 0.66)
        self.declare_parameter('reid_hijack_evict_frames', 2)
        self.declare_parameter('reid_swap_guard_margin', 0.12)
        self.declare_parameter('reid_gallery_ttl_sec', 15.0)
        self.declare_parameter('reid_remap_ids', True)
        self.declare_parameter('reid_enable_swap_guard', True)
        self.declare_parameter('reid_overlap_freeze_iou', 0.25)
        self.declare_parameter('reid_strict_locked_identity', False)
        self.declare_parameter('reid_locked_identity_threshold', 0.84)

        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('debug_image_max_hz', 15.0)
        self.declare_parameter('debug_image_only_when_subscribed', True)
        self.declare_parameter('log_stats_interval_sec', 5.0)

    def _load_runtime_settings(self) -> None:
        p = lambda name: self.get_parameter(name).value
        self._image_topic = str(p('image_topic'))
        self._camera_info_topic = str(p('camera_info_topic'))
        self._behavior_state_topic = str(p('behavior_state_topic'))
        self._detections_topic = str(p('detections_topic'))
        self._debug_image_topic = str(p('debug_image_topic'))
        self._max_frame_age_sec = float(p('max_frame_age_sec'))

        self._motion_enabled = bool(p('reid_motion_guard_enabled'))
        self._lidar_corroboration = self._motion_enabled and bool(p('reid_motion_lidar_corroboration_enabled'))
        self._lidar_topic = str(p('reid_motion_lidar_topic'))
        self._motion_world = str(p('reid_motion_world_frame'))
        self._motion_optical = str(p('reid_motion_optical_frame'))
        self._motion_limits = MotionLimits(
            max_target_speed_mps=float(p('reid_motion_max_target_speed_mps')),
            max_anchor_age_s=5., max_pose_skew_s=0., position_error_m=.08,
            bearing_error_rad=.07, max_ego_speed_mps=2., max_ego_yaw_rate_rps=3.,
            max_observation_age_s=.35)
        self._publish_debug_image = bool(p('publish_debug_image'))
        self._debug_image_max_hz = max(0.5, float(p('debug_image_max_hz')))
        self._debug_only_when_sub = bool(p('debug_image_only_when_subscribed'))
        self._log_stats_interval_sec = float(p('log_stats_interval_sec'))

        reid_cfg = ReIDConfig(
            enabled=bool(p('reid_enabled')),
            resize_width=int(p('reid_resize_width')),
            resize_height=int(p('reid_resize_height')),
            num_stripes=int(p('reid_num_stripes')),
            hsv_weight=float(p('reid_hsv_weight')),
            spatial_weight=float(p('reid_spatial_weight')),
            aspect_weight=float(p('reid_aspect_weight')),
            inner_margin_ratio=float(p('reid_inner_margin_ratio')),
            ema_alpha=float(p('reid_ema_alpha')),
            ema_gate_thresh=float(p('reid_ema_gate_thresh')),
            reacquire_threshold=float(p('reid_reacquire_thresh')),
            identity_verify_thresh=float(p('reid_identity_verify_thresh')),
            hijack_evict_frames=int(p('reid_hijack_evict_frames')),
            swap_guard_margin=float(p('reid_swap_guard_margin')),
            gallery_ttl_sec=float(p('reid_gallery_ttl_sec')),
            remap_ids=bool(p('reid_remap_ids')),
            enable_swap_guard=bool(p('reid_enable_swap_guard')),
            overlap_freeze_iou=float(p('reid_overlap_freeze_iou')),
            strict_locked_identity=bool(p('reid_strict_locked_identity')),
            locked_identity_threshold=float(p('reid_locked_identity_threshold')),
        )

        self._cfg = PerceptionConfig(
            backend=str(p('backend')),
            model_path=_resolve_package_path(str(p('model_path'))),
            device=str(p('device')),
            imgsz=int(p('imgsz')),
            use_half=bool(p('use_half')),
            warmup_on_start=bool(p('warmup_on_start')),
            allow_mock_fallback=bool(p('allow_mock_fallback')),
            target_classes=[str(c) for c in (p('target_classes') or [])],
            conf_thresh=float(p('conf_thresh')),
            low_conf_thresh=float(p('low_conf_thresh')),
            iou_thresh=float(p('iou_thresh')),
            tracker_config=_resolve_package_path(str(p('tracker_config'))),
            use_ultralytics_tracker=bool(p('use_ultralytics_tracker')),
            short_gap_reassociation_sec=float(p('short_gap_reassociation_sec')),
            enable_padded_redetection=bool(p('enable_padded_redetection')),
            track_high_thresh=float(p('track_high_thresh')),
            track_low_thresh=float(p('track_low_thresh')),
            new_track_thresh=float(p('new_track_thresh')),
            track_buffer=int(p('track_buffer')),
            match_thresh=float(p('match_thresh')),
            default_width=int(p('default_width')),
            default_height=int(p('default_height')),
            default_hfov_rad=float(p('default_hfov_rad')),
            reid=reid_cfg,
        )

    def _cloud_event(self, reason):
        with self._state_lock:
            self._cloud_stats[reason] += 1

    def _on_cloud(self, msg):
        # Do not unpack on executor thread. Store bounded message references only.
        if (not msg.header.frame_id or not 0 < len(msg.data) <= MAX_CLOUD_BYTES or
                not 0 < msg.width*msg.height <= MAX_CLOUD_POINTS):
            self._cloud_event('cloud_packet_outside_bounds')
            return
        ns = int(msg.header.stamp.sec)*10**9 + int(msg.header.stamp.nanosec)
        if ns > 0:
            with self._state_lock:
                self._clouds.append((ns,msg))
                self._cloud_stats['cloud_received'] += 1
        else:
            self._cloud_event('cloud_bad_stamp')

    def _on_image(self, msg: Image) -> None:
        self._frame_buffer.put(msg)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        intr = intrinsics_from_camera_info(
            msg,
            default_width=self._cfg.default_width,
            default_height=self._cfg.default_height,
            default_hfov_rad=self._cfg.default_hfov_rad,
        )
        with self._state_lock:
            self._intrinsics = intr
            if self._motion_enabled:
                k = msg.k
                calibrated = (msg.width > 0 and msg.height > 0 and len(k) == 9
                              and all(math.isfinite(float(v)) for v in k)
                              and k[0] > 1 and k[4] > 1 and 0 < k[2] < msg.width
                              and 0 < k[5] < msg.height and k[1] == k[3] == k[6] == k[7] == 0
                              and abs(k[8]-1.) < 1e-6 and all(v == 0. for v in msg.d))
                self._calibrated_frame = msg.header.frame_id if calibrated else ''

    def _on_behavior_state(self, msg: BehaviorState) -> None:
        tid = int(msg.locked_target_id)
        with self._state_lock:
            new_id = tid if tid > 0 else None
            if self._motion_enabled:
                ns = int(msg.header.stamp.sec)*10**9 + int(msg.header.stamp.nanosec)
                if ns < self._last_behavior_ns:
                    return
                self._last_behavior_ns = ns
                if self._locked_target_id != new_id:
                    self._lock_generation += 1
                    if self._locked_target_id is not None:
                        self._unlock_generation += 1
            self._locked_target_id = new_id

    def _motion_context(self, msg, intr, calib_frame):
        from rclpy.time import Time
        from tf2_ros import TransformException
        stamp = Time.from_msg(msg.header.stamp)
        frame = msg.header.frame_id
        if (not frame or frame != self._motion_optical or frame != calib_frame or
                stamp.nanoseconds <= 0 or intr is None or
                (msg.width,msg.height) != (intr.width,intr.height)):
            intr = None

        def read_pose():
            # Resolution is lazy (after inference), exact-time, no wait or latest fallback.
            try:
                tf = self._motion_tf.lookup_transform(self._motion_world,frame,stamp)
            except TransformException:
                return None
            tr = tf.transform
            q = tr.rotation
            tf_ns = Time.from_msg(tf.header.stamp).nanoseconds
            if tf_ns != stamp.nanoseconds:
                return None
            return OpticalTransform(tr.translation.x,tr.translation.y,(q.x,q.y,q.z,q.w),tf_ns)
        def read_cloud():
            with self._state_lock:
                sample = select_cloud(self._clouds,stamp.nanoseconds)
                if sample is None:
                    reason = ('no_cloud_received' if not self._clouds else
                              'only_future_cloud' if all(ns>stamp.nanoseconds for ns,_ in self._clouds)
                              else 'no_fresh_past_cloud')
                    self._cloud_stats[reason] += 1
            if sample is None:
                return None
            cloud_ns, cloud = sample
            # Two-time transform: compensate robot motion between laser acquisition
            # and image acquisition. Zero timeout; neither time may fall back to latest.
            try:
                tf = self._motion_tf.lookup_transform_full(
                    frame,stamp,cloud.header.frame_id,Time.from_msg(cloud.header.stamp),self._motion_world)
            except TransformException as exc:
                self._cloud_event('cloud_tf_'+type(exc).__name__)
                return None
            if tf.header.frame_id != frame or tf.child_frame_id != cloud.header.frame_id:
                self._cloud_event('cloud_tf_frame_mismatch')
                return None
            try:
                xyz = unpack_xyz(cloud)
                if xyz is None:
                    self._cloud_event('unsupported_pointcloud_layout')
                    return None
                rot = tf.transform.rotation
                t = tf.transform.translation
                xyz = transform_xyz(xyz,(rot.x,rot.y,rot.z,rot.w),(t.x,t.y,t.z))
            except (ValueError,TypeError,BufferError,OverflowError):
                self._cloud_event('pointcloud_decode_error')
                return None
            if xyz is None or len(xyz) == 0:
                self._cloud_event('no_finite_transformed_points')
                return None
            self._cloud_event('cloud_ready')
            return xyz,cloud_ns
        return FrameMotionContext(stamp.nanoseconds,intr,read_pose,
                                  lambda: self.get_clock().now().nanoseconds,self._motion_limits,
                                  read_cloud=read_cloud if self._lidar_corroboration else None,
                                  on_event=self._cloud_event if self._lidar_corroboration else None)

    def _inference_loop(self) -> None:
        while not self._stop_event.is_set() and rclpy.ok():
            buffered = self._frame_buffer.take_latest(
                timeout_sec=0.05,
                max_age_sec=self._max_frame_age_sec,
            )
            if buffered is None:
                continue

            msg: Image = buffered.payload
            t_start = time.perf_counter()
            try:
                frame_bgr = ros_image_to_bgr(msg)
            except Exception as exc:
                self.get_logger().warning(f'Failed to decode /camera/image_raw: {exc}')
                continue

            with self._state_lock:
                intrinsics = self._intrinsics
                locked_id = self._locked_target_id
                generation = self._lock_generation
                calibrated_frame = self._calibrated_frame
                unlock_generation = self._unlock_generation

            if self._motion_enabled and unlock_generation != self._worker_unlock_generation:
                self.pipeline.reset_motion_lock()
                self._worker_unlock_generation = unlock_generation

            t_inf_start = time.perf_counter()
            records = self.pipeline.process_frame(
                frame_bgr=frame_bgr,
                now_sec=time.monotonic(),
                intrinsics=intrinsics,
                locked_target_id=locked_id,
                **({'motion_context': self._motion_context(msg,intrinsics,calibrated_frame)}
                   if self._motion_enabled else {}),
            )
            infer_ms = (time.perf_counter() - t_inf_start) * 1000.0

            # Processing can outlive the freshness budget even when dequeue was
            # timely. Never let an old result overwrite current target state.
            if (self._max_frame_age_sec > 0.0 and
                    time.monotonic() - buffered.arrival_mono_sec > self._max_frame_age_sec):
                self._expired_result_count += 1
                continue

            header = msg.header
            if not header.frame_id:
                header.frame_id = 'camera_optical_frame'
            out_msg = build_target_array_msg(
                records,
                header=header,
                target_array_cls=TargetArray,
                target_state_cls=TargetState,
            )
            if self._motion_enabled:
                with self._state_lock:
                    if generation != self._lock_generation:
                        continue
                    self._det_pub.publish(out_msg)
            else:
                self._det_pub.publish(out_msg)

            pipeline_ms = (time.perf_counter() - t_start) * 1000.0
            now_mono = time.monotonic()
            self._perf.record(infer_ms, pipeline_ms, now_mono)

            if self._debug_pub is not None:
                should_pub = (now_mono - self._last_debug_pub_mono) >= (1.0 / self._debug_image_max_hz)
                if should_pub and (
                    not self._debug_only_when_sub or self._debug_pub.get_subscription_count() > 0
                ):
                    overlay = draw_debug_overlay(
                        frame_bgr,
                        records,
                        fps=self._perf.fps,
                        latency_ms=self._perf.avg_pipeline_ms,
                        locked_target_id=locked_id,
                    )
                    self._debug_pub.publish(bgr_to_ros_image(overlay, header=header, msg_cls=Image))
                    self._last_debug_pub_mono = now_mono

            if self._log_stats_interval_sec > 0.0 and (now_mono - self._last_stats_log_mono) >= self._log_stats_interval_sec:
                st = self._frame_buffer.stats()
                if self._lidar_corroboration:
                    with self._state_lock:
                        counts = dict(self._cloud_stats)
                    self.get_logger().info(f'V2 lidar acquisition counts={counts}')
                if self._motion_enabled:
                    self.get_logger().info(
                        f'V2 frozen negative counts={self.pipeline.reid_gallery.locked_negative_counts}')
                self.get_logger().info(
                    f'Perception FPS={self._perf.fps:.1f} '
                    f'(infer={self._perf.avg_inference_ms:.1f}ms, pipe={self._perf.avg_pipeline_ms:.1f}ms) '
                    f'| rx={st["received"]} proc={st["processed"]} '
                    f'drop_overwrite={st["dropped_overwrite"]} drop_stale={st["dropped_stale"]} '
                    f'drop_result_stale={self._expired_result_count} '
                    f'targets={len(records)}'
                )
                self._last_stats_log_mono = now_mono

    def destroy_node(self) -> bool:
        self._stop_event.set()
        self._frame_buffer.close()
        if self._worker.is_alive():
            self._worker.join(timeout=1.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = YoloByteTrackNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
