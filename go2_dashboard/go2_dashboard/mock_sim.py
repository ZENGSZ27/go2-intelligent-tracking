"""Standalone mock telemetry & synthetic video generator for UI dev/testing (--standalone-demo / mock_mode)."""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Dict, List, Optional

import numpy as np

from .metrics import TelemetryStore, cv2
from .models import BEHAVIOR_STATE_NAMES, TRACKING_STATUS_NAMES


class MockTelemetryDriver:
    """Drives realistic synthetic robot tracking telemetry in standalone mock mode."""

    def __init__(self, store: TelemetryStore):
        self.store = store
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._mode_state: int = 1  # STATE_TRACKING
        self._locked_id: int = 1
        self._estop_active: bool = False
        self._estop_reason: str = ''
        self._state_entered_mono: float = time.monotonic()

        self._robot_x: float = 0.0
        self._robot_y: float = 0.0
        self._robot_yaw: float = 0.0
        self._vx: float = 0.0
        self._wz: float = 0.0
        self._t0: float = time.monotonic()

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run_loop, name='mock_telemetry_driver', daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)

    def handle_tracking_mode(self, command: str) -> Dict[str, Any]:
        with self._lock:
            now = time.monotonic()
            if self._estop_active and command != 'reset':
                return {
                    'success': False,
                    'current_state': 5,
                    'state_name': 'ESTOP',
                    'message': 'Release auxiliary E-stop before changing tracking mode',
                }
            mapping = {
                'start': (1 if self._locked_id >= 0 else 3, 'Started intelligent tracking'),
                'resume': (1 if self._locked_id >= 0 else 3, 'Resumed tracking'),
                'pause': (4, 'Tracking paused'),
                'stop': (0, 'Tracking stopped'),
                'search': (3, 'Searching for target'),
                'reset': (0, 'Reset to IDLE'),
            }
            if command not in mapping:
                return {
                    'success': False,
                    'current_state': self._mode_state,
                    'state_name': BEHAVIOR_STATE_NAMES.get(self._mode_state, 'IDLE'),
                    'message': f'Unknown command: {command}',
                }
            new_state, msg = mapping[command]
            if command == 'stop':
                self._locked_id = -1
            elif command in ('start', 'resume') and self._locked_id < 0:
                self._locked_id = 1
                new_state = 1
            self._mode_state = new_state
            self._state_entered_mono = now
            self.store.add_log('info', 'mock_behavior', f'{msg} (mode={BEHAVIOR_STATE_NAMES[new_state]})')
            return {
                'success': True,
                'current_state': new_state,
                'state_name': BEHAVIOR_STATE_NAMES[new_state],
                'message': msg,
            }

    def handle_target_lock(
        self,
        lock: bool,
        target_id: int,
        target_class: str,
        norm_x: float,
        norm_y: float,
    ) -> Dict[str, Any]:
        with self._lock:
            if not lock:
                self._locked_id = -1
                if self._mode_state in (1, 2):
                    self._mode_state = 0
                return {
                    'success': True,
                    'locked_target_id': -1,
                    'message': 'Target unlocked',
                }
            chosen_id = target_id if target_id > 0 else 1
            if target_id <= 0 and norm_x >= 0.0:
                chosen_id = 1 if norm_x < 0.62 else 2
            self._locked_id = chosen_id
            if self._mode_state == 0 and not self._estop_active:
                self._mode_state = 1
            self.store.add_log('info', 'mock_behavior', f'Locked target #{chosen_id} ({target_class})')
            return {
                'success': True,
                'locked_target_id': chosen_id,
                'message': f'Locked onto {target_class} #{chosen_id}',
            }

    def handle_estop(self, engage: bool, reason: str) -> Dict[str, Any]:
        with self._lock:
            self._estop_active = bool(engage)
            self._estop_reason = reason
            if engage:
                self._mode_state = 5
                msg = f'Auxiliary E-stop engaged: {reason}'
            else:
                if self._mode_state == 5:
                    self._mode_state = 4 if self._locked_id >= 0 else 0
                msg = f'Auxiliary E-stop released: {reason}'
            return {
                'success': True,
                'estop_active': self._estop_active,
                'message': msg,
            }

    def step(self, dt: float = 0.05) -> None:
        now = time.monotonic()
        elapsed = now - self._t0
        with self._lock:
            # Target 1 follows gentle figure-8 ahead of robot; Target 2 crosses occasionally
            t1_dist = 1.65 + 0.45 * math.sin(elapsed * 0.55)
            t1_bearing = 0.28 * math.sin(elapsed * 0.42)
            t2_dist = 2.85 + 0.30 * math.cos(elapsed * 0.4)
            t2_bearing = -0.45 + 0.15 * math.sin(elapsed * 0.6)

            occluded = (int(elapsed) % 18) in (12, 13) and self._mode_state in (1, 2)
            active_state = self._mode_state
            if self._estop_active:
                active_state = 5
            elif active_state == 1 and occluded:
                active_state = 2
            elif active_state == 2 and not occluded:
                active_state = 1

            # Motion simulation
            if active_state == 1:
                cmd_vx = max(-0.20, min(0.38, 0.55 * (t1_dist - 1.20)))
                cmd_wz = max(-0.70, min(0.70, 1.35 * t1_bearing))
            elif active_state == 2:
                cmd_vx = 0.12
                cmd_wz = 0.25 * math.sin(elapsed)
            elif active_state == 3:
                cmd_vx = 0.0
                cmd_wz = 0.40
            else:
                cmd_vx = 0.0
                cmd_wz = 0.0

            # Simulate obstacle slowdown near pillar
            obs_dist = 0.78 + 0.42 * math.cos(elapsed * 0.5)
            risk_level = 0
            speed_scale = 1.0
            active_reason = 'Nominal'
            if self._estop_active:
                risk_level = 3
                speed_scale = 0.0
                active_reason = self._estop_reason or 'Dashboard auxiliary E-stop'
            elif obs_dist < 0.46:
                risk_level = 2
                speed_scale = 0.0
                active_reason = f'Front obstacle stop ({obs_dist:.2f}m)'
            elif obs_dist < 0.90:
                risk_level = 1
                speed_scale = 0.52
                active_reason = f'Obstacle slowdown ({obs_dist:.2f}m)'

            auth_vx = cmd_vx * speed_scale
            auth_wz = cmd_wz * speed_scale
            self._vx += (auth_vx - self._vx) * min(1.0, dt * 4.5)
            self._wz += (auth_wz - self._wz) * min(1.0, dt * 5.0)
            self._robot_yaw += self._wz * dt
            self._robot_x += self._vx * math.cos(self._robot_yaw) * dt
            self._robot_y += self._vx * math.sin(self._robot_yaw) * dt

            # Build camera detections (640x360)
            w, h = 640, 360
            cx1 = int(w * (0.5 - t1_bearing / 1.4))
            cy1 = int(h * 0.52)
            bw1 = int(max(48, min(140, 165 / max(0.7, t1_dist))))
            bh1 = int(bw1 * 2.1)
            det1 = {
                'target_id': 1,
                'class_name': 'person',
                'confidence': 0.91 if not occluded else 0.42,
                'bbox': [cx1 - bw1 // 2, cy1 - bh1 // 2, cx1 + bw1 // 2, cy1 + bh1 // 2],
                'center_x': float(cx1),
                'center_y': float(cy1),
                'distance': round(t1_dist, 3),
                'bearing': round(t1_bearing, 3),
                'distance_valid': not occluded,
                'tracking_status': 2 if occluded else 1,
                'tracking_status_name': TRACKING_STATUS_NAMES[2 if occluded else 1],
                'reid_similarity': 0.89 if not occluded else 0.74,
            }

            cx2 = int(w * (0.5 - t2_bearing / 1.4))
            cy2 = int(h * 0.50)
            bw2, bh2 = 54, 118
            det2 = {
                'target_id': 2,
                'class_name': 'person',
                'confidence': 0.84,
                'bbox': [cx2 - bw2 // 2, cy2 - bh2 // 2, cx2 + bw2 // 2, cy2 + bh2 // 2],
                'center_x': float(cx2),
                'center_y': float(cy2),
                'distance': round(t2_dist, 3),
                'bearing': round(t2_bearing, 3),
                'distance_valid': True,
                'tracking_status': 1,
                'tracking_status_name': 'TRACKING',
                'reid_similarity': 0.52,
            }
            targets = [det2] if occluded else [det1, det2]

            # Generate synthetic LaserScan (360 rays)
            num_rays = 360
            ranges: List[float] = []
            for i in range(num_rays):
                ang = -math.pi + i * (2.0 * math.pi / num_rays)
                r = 6.5 + 0.4 * math.sin(3.0 * ang)
                # Static pillar at (obs_dist, -0.35)
                if abs(ang - (-0.38)) < 0.16:
                    r = min(r, obs_dist)
                # Target person signature
                if abs(ang - t1_bearing) < 0.12:
                    r = min(r, t1_dist)
                if abs(ang - t2_bearing) < 0.10:
                    r = min(r, t2_dist)
                ranges.append(r)

            # Synthetic BGR frame
            frame = self._render_mock_frame(w, h, targets, self._locked_id, elapsed)

            self.store.update_camera_frame(
                frame,
                is_debug=False,
                msg_stamp_sec=now - 0.018,
                receive_time_sec=now,
                now_mono=now,
            )
            self.store.update_detections(targets, now_mono=now)

            active_target = det1 if self._locked_id == 1 else det2
            self.store.update_target(
                {
                    **active_target,
                    'velocity': {'x': round(0.18 * math.cos(elapsed * 0.55), 3), 'y': 0.0, 'z': 0.0},
                    'position_3d': {
                        'x': round(active_target['distance'] * math.cos(active_target['bearing']), 3),
                        'y': round(active_target['distance'] * math.sin(active_target['bearing']), 3),
                        'z': 0.0,
                    },
                },
                msg_stamp_sec=now - 0.022,
                receive_time_sec=now,
                now_mono=now,
            )
            self.store.update_behavior_state(
                {
                    'state': active_state,
                    'state_name': BEHAVIOR_STATE_NAMES[active_state],
                    'locked_target_id': self._locked_id,
                    'target_class': 'person',
                    'target_distance': active_target['distance'],
                    'target_bearing': active_target['bearing'],
                    'state_elapsed_sec': round(now - self._state_entered_mono, 2),
                    'status_reason': 'Mock occlusion prediction' if active_state == 2 else 'Mock demo stream',
                },
                now_mono=now,
            )
            self.store.update_safety_status(
                {
                    'estop_active': self._estop_active,
                    'safe_to_move': (not self._estop_active) and risk_level < 2,
                    'risk_level': risk_level,
                    'min_obstacle_distance': round(obs_dist, 3),
                    'speed_scale': speed_scale,
                    'cmd_timeout': False,
                    'sensor_timeout': False,
                    'lidar_fusion_fallback': occluded,
                    'active_reason': active_reason,
                },
                now_mono=now,
            )
            self.store.update_cmd_vel(cmd_vx, 0.0, cmd_wz, from_safety=False, now_mono=now)
            self.store.update_cmd_vel(auth_vx, 0.0, auth_wz, from_safety=True, now_mono=now)
            self.store.update_odom(self._robot_x, self._robot_y, self._robot_yaw, self._vx, 0.0, self._wz, now_mono=now)
            self.store.update_scan(ranges, -math.pi, 2.0 * math.pi / num_rays, 0.15, 12.0, now_mono=now)

            # Periodic mock gesture indicator pulse
            if int(elapsed) % 15 in (3, 4):
                self.store.update_gesture(
                    {
                        'gesture_name': 'THUMB_UP',
                        'gesture_code': 1,
                        'finger_count': 1,
                        'confidence': 0.94,
                        'hold_duration': 0.95,
                        'triggered': int(elapsed) % 15 == 4,
                        'point_x_norm': 0.5,
                        'point_y_norm': 0.5,
                    },
                    now_mono=now,
                )
            else:
                self.store.update_gesture(
                    {
                        'gesture_name': 'NONE',
                        'gesture_code': 0,
                        'finger_count': 0,
                        'confidence': 0.0,
                        'hold_duration': 0.0,
                        'triggered': False,
                        'point_x_norm': 0.0,
                        'point_y_norm': 0.0,
                    },
                    now_mono=now,
                )

    @staticmethod
    def _render_mock_frame(
        width: int,
        height: int,
        targets: List[Dict[str, Any]],
        locked_id: int,
        elapsed: float,
    ) -> np.ndarray:
        img = np.zeros((height, width, 3), dtype=np.uint8)
        img[: height // 2, :] = (38, 28, 22)
        img[height // 2 :, :] = (44, 42, 38)
        if cv2 is not None:
            # Horizon & floor perspective lines
            cv2.line(img, (0, height // 2), (width, height // 2), (80, 75, 65), 1)
            for offset in (-260, -140, -50, 50, 140, 260):
                cv2.line(img, (width // 2 + offset // 3, height // 2), (width // 2 + offset, height), (62, 58, 52), 1)
            for t in targets:
                x1, y1, x2, y2 = [int(v) for v in t['bbox']]
                tid = int(t['target_id'])
                fill = (95, 165, 110) if tid == locked_id else (120, 110, 145)
                cx = (x1 + x2) // 2
                head_r = max(10, (x2 - x1) // 4)
                cv2.circle(img, (cx, max(20, y1 + head_r + 4)), head_r, fill, -1)
                cv2.rectangle(img, (x1 + 6, y1 + head_r * 2 + 6), (x2 - 6, y2 - 6), fill, -1)
            cv2.putText(
                img,
                f'MOCK DEMO CAM  t={elapsed:05.1f}s',
                (14, height - 14),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (180, 210, 225),
                1,
                cv2.LINE_AA,
            )
        return img

    def _run_loop(self) -> None:
        dt = 0.05
        while not self._stop_event.is_set():
            self.step(dt=dt)
            self._stop_event.wait(dt)
