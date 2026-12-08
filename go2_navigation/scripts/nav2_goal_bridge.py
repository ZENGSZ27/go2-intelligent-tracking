#!/usr/bin/env python3
"""Translate /perception/target into local standoff PoseStamped / NavigateToPose goals for Nav2 MPPI."""

from __future__ import annotations

import math
from typing import Optional, Tuple


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def compute_standoff_goal_odom(
    robot_pose_xyyaw: Tuple[float, float, float],
    target_rel_xy: Tuple[float, float],
    standoff_distance_m: float = 1.20,
    min_goal_distance_m: float = 0.25,
) -> Optional[Tuple[float, float, float]]:
    """Compute a Nav2 goal pose (gx, gy, gyaw) in odom frame standing off from target.

    Places the goal `standoff_distance_m` in front of the target along the robot->target
    line, oriented toward the target. Returns None if target coordinates are non-finite.
    """
    rx, ry, ryaw = robot_pose_xyyaw
    tx_b, ty_b = target_rel_xy
    if not (
        math.isfinite(rx) and math.isfinite(ry) and math.isfinite(ryaw)
        and math.isfinite(tx_b) and math.isfinite(ty_b)
    ):
        return None

    dist = math.hypot(tx_b, ty_b)
    if dist < 1e-3:
        return None

    c = math.cos(ryaw)
    s = math.sin(ryaw)
    tx_o = rx + tx_b * c - ty_b * s
    ty_o = ry + tx_b * s + ty_b * c

    ux = (tx_o - rx) / dist
    uy = (ty_o - ry) / dist
    desired_travel = max(0.0, dist - standoff_distance_m)
    if desired_travel < min_goal_distance_m:
        # Hold current position facing target
        gx, gy = rx, ry
    else:
        gx = tx_o - standoff_distance_m * ux
        gy = ty_o - standoff_distance_m * uy
    gyaw = math.atan2(ty_o - gy, tx_o - gx) if math.hypot(tx_o - gx, ty_o - gy) > 1e-3 else math.atan2(uy, ux)
    return (gx, gy, gyaw)


def should_send_goal_update(
    new_goal: Tuple[float, float, float],
    last_goal: Optional[Tuple[float, float, float]],
    min_shift_m: float = 0.25,
    min_yaw_diff_rad: float = 0.20,
) -> bool:
    if last_goal is None:
        return True
    dist_shift = math.hypot(new_goal[0] - last_goal[0], new_goal[1] - last_goal[1])
    yaw_diff = abs(math.atan2(math.sin(new_goal[2] - last_goal[2]), math.cos(new_goal[2] - last_goal[2])))
    return dist_shift >= min_shift_m or yaw_diff >= min_yaw_diff_rad


def main() -> None:
    from geometry_msgs.msg import PoseStamped
    from go2_interfaces.msg import BehaviorState, TargetState
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

    class Nav2GoalBridge(Node):
        def __init__(self) -> None:
            super().__init__('nav2_goal_bridge')
            self.declare_parameter('target_topic', '/perception/target')
            self.declare_parameter('behavior_topic', '/behavior/state')
            self.declare_parameter('odom_topic', '/odom')
            self.declare_parameter('goal_pose_topic', '/navigation/goal_pose')
            self.declare_parameter('action_name', 'navigate_to_pose')
            self.declare_parameter('odom_frame', 'odom')
            self.declare_parameter('standoff_distance_m', 1.20)
            self.declare_parameter('min_goal_shift_m', 0.25)
            self.declare_parameter('min_yaw_diff_rad', 0.20)
            self.declare_parameter('update_rate_hz', 2.0)
            self.declare_parameter('target_timeout_sec', 0.60)
            self.declare_parameter('use_action_client', True)

            target_topic = str(self.get_parameter('target_topic').value)
            behavior_topic = str(self.get_parameter('behavior_topic').value)
            odom_topic = str(self.get_parameter('odom_topic').value)
            goal_pose_topic = str(self.get_parameter('goal_pose_topic').value)
            action_name = str(self.get_parameter('action_name').value)
            self._odom_frame = str(self.get_parameter('odom_frame').value)
            self._standoff_m = float(self.get_parameter('standoff_distance_m').value)
            self._min_shift_m = float(self.get_parameter('min_goal_shift_m').value)
            self._min_yaw_rad = float(self.get_parameter('min_yaw_diff_rad').value)
            rate_hz = max(0.5, float(self.get_parameter('update_rate_hz').value))
            self._target_timeout_sec = float(self.get_parameter('target_timeout_sec').value)
            self._use_action = bool(self.get_parameter('use_action_client').value)

            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self._goal_pub = self.create_publisher(PoseStamped, goal_pose_topic, qos)
            self.create_subscription(TargetState, target_topic, self._target_cb, qos)
            self.create_subscription(BehaviorState, behavior_topic, self._behavior_cb, qos)
            self.create_subscription(Odometry, odom_topic, self._odom_cb, qos)

            self._action_client = ActionClient(self, NavigateToPose, action_name) if self._use_action else None
            self._goal_handle = None

            self._robot_pose: Optional[Tuple[float, float, float]] = None
            self._latest_target: Optional[TargetState] = None
            self._last_target_ns: int = 0
            self._behavior_active: bool = True
            self._last_goal: Optional[Tuple[float, float, float]] = None
            self._pending_goal: Optional[Tuple[float, float, float]] = None

            self._timer = self.create_timer(1.0 / rate_hz, self._on_timer)

        def _odom_cb(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            self._robot_pose = (float(p.x), float(p.y), quat_to_yaw(q.x, q.y, q.z, q.w))

        def _target_cb(self, msg: TargetState) -> None:
            self._latest_target = msg
            self._last_target_ns = self.get_clock().now().nanoseconds

        def _behavior_cb(self, msg: BehaviorState) -> None:
            self._behavior_active = msg.state in (
                BehaviorState.STATE_TRACKING,
                BehaviorState.STATE_OCCLUDED_PREDICT,
            )
            if not self._behavior_active:
                self._cancel_active_goal()

        def _cancel_active_goal(self) -> None:
            if self._goal_handle is not None:
                try:
                    self._goal_handle.cancel_goal_async()
                except Exception:
                    pass
                self._goal_handle = None
            self._last_goal = None
            self._pending_goal = None

        def _on_timer(self) -> None:
            if not self._behavior_active or self._robot_pose is None or self._latest_target is None:
                return
            now_ns = self.get_clock().now().nanoseconds
            age_sec = (now_ns - self._last_target_ns) * 1e-9 if self._last_target_ns > 0 else math.inf
            if age_sec > self._target_timeout_sec or not self._latest_target.distance_valid:
                self._cancel_active_goal()
                return

            goal_xyyaw = compute_standoff_goal_odom(
                self._robot_pose,
                (self._latest_target.position_3d.x, self._latest_target.position_3d.y),
                standoff_distance_m=self._standoff_m,
            )
            if goal_xyyaw is None:
                return
            if self._use_action and self._action_client is not None:
                if not self._action_client.server_is_ready():
                    return
                if self._pending_goal is not None:
                    return

            if not should_send_goal_update(
                goal_xyyaw, self._last_goal, self._min_shift_m, self._min_yaw_rad
            ):
                return

            pose_msg = PoseStamped()
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = self._odom_frame
            pose_msg.pose.position.x = goal_xyyaw[0]
            pose_msg.pose.position.y = goal_xyyaw[1]
            qx, qy, qz, qw = yaw_to_quat(goal_xyyaw[2])
            pose_msg.pose.orientation.x = qx
            pose_msg.pose.orientation.y = qy
            pose_msg.pose.orientation.z = qz
            pose_msg.pose.orientation.w = qw
            self._goal_pub.publish(pose_msg)

            if self._action_client is not None:
                goal_msg = NavigateToPose.Goal()
                goal_msg.pose = pose_msg
                self._pending_goal = goal_xyyaw
                future = self._action_client.send_goal_async(goal_msg)
                future.add_done_callback(self._goal_response_cb)
            else:
                self._last_goal = goal_xyyaw

        def _goal_response_cb(self, future) -> None:
            pending = self._pending_goal
            self._pending_goal = None
            try:
                handle = future.result()
                if handle is not None and handle.accepted:
                    self._goal_handle = handle
                    if pending is not None:
                        self._last_goal = pending
                    res_fut = handle.get_result_async()
                    res_fut.add_done_callback(self._goal_result_cb)
                else:
                    self._last_goal = None
            except Exception:
                self._last_goal = None

        def _goal_result_cb(self, future) -> None:
            self._goal_handle = None
            self._last_goal = None

    rclpy.init()
    node = Nav2GoalBridge()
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
