#!/usr/bin/env python3
"""Target actor and dynamic obstacle Gazebo trajectory controller."""
import math
import os
from typing import Dict, List, Optional

from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from go2_simulation.trajectories import (
    SUPPORTED_TRAJECTORIES,
    compute_distractor_pose,
    compute_obstacle_pose,
    compute_target_pose,
    load_obstacle_specs,
)

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:  # pragma: no cover
    get_package_share_directory = None


def default_obstacles_yaml_path() -> str:
    if get_package_share_directory is not None:
        try:
            share_dir = get_package_share_directory('go2_simulation')
            candidate = os.path.join(share_dir, 'config', 'dynamic_obstacles.yaml')
            if os.path.isfile(candidate):
                return candidate
        except Exception:
            pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, '..', 'config', 'dynamic_obstacles.yaml'))


class TargetActorController(Node):
    """Moves target_person (and optional distractor/dynamic obstacles) along benchmark paths."""

    def __init__(self):
        super().__init__('target_actor_controller')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('trajectory', 'straight')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('target_entity', 'target_person')
        self.declare_parameter('distractor_entity', 'distractor_person')
        self.declare_parameter('enable_distractor', False)
        self.declare_parameter('manage_obstacles', False)
        self.declare_parameter('obstacles_yaml', '')
        self.declare_parameter('target_speed_mps', 0.28)
        self.declare_parameter('distractor_speed_mps', 0.32)
        self.declare_parameter('startup_delay_sec', 0.0)
        self.declare_parameter('service_name', '/gazebo/set_entity_state')
        self.declare_parameter('gt_topic', '/sim/target_gt')
        self.declare_parameter('obstacles_gt_topic', '/sim/obstacles_gt')
        self.declare_parameter('gt_frame_id', 'world')

        self.trajectory = str(self.get_parameter('trajectory').value).strip().lower()
        if self.trajectory not in SUPPORTED_TRAJECTORIES:
            raise ValueError(
                f"Unsupported trajectory '{self.trajectory}'. Expected one of {SUPPORTED_TRAJECTORIES}."
            )

        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.target_entity = str(self.get_parameter('target_entity').value).strip()
        self.distractor_entity = str(self.get_parameter('distractor_entity').value).strip()
        self.enable_distractor = (
            bool(self.get_parameter('enable_distractor').value)
            or self.trajectory == 'multi_target_cross'
        )
        self.manage_obstacles = bool(self.get_parameter('manage_obstacles').value)
        self.target_speed = float(self.get_parameter('target_speed_mps').value)
        self.distractor_speed = float(self.get_parameter('distractor_speed_mps').value)
        self.startup_delay_sec = float(self.get_parameter('startup_delay_sec').value)
        self.service_name = str(self.get_parameter('service_name').value)
        self.gt_topic = str(self.get_parameter('gt_topic').value)
        self.obstacles_gt_topic = str(self.get_parameter('obstacles_gt_topic').value)
        self.gt_frame_id = str(self.get_parameter('gt_frame_id').value)

        self.obstacle_specs: List[Dict] = []
        if self.manage_obstacles:
            yaml_param = str(self.get_parameter('obstacles_yaml').value).strip()
            yaml_path = yaml_param if yaml_param else default_obstacles_yaml_path()
            cfg = load_obstacle_specs(yaml_path)
            self.obstacle_specs = cfg['obstacles']

        self.target_gt_pub = self.create_publisher(PoseStamped, self.gt_topic, 10)
        self.obstacles_gt_pub = self.create_publisher(PoseArray, self.obstacles_gt_topic, 10)
        self.traj_cmd_sub = self.create_subscription(
            String, '/sim/trajectory_cmd', self._traj_cmd_cb, 10
        )

        self.cli = self.create_client(SetEntityState, self.service_name)
        self._fallback_cli = (
            self.create_client(SetEntityState, '/set_entity_state')
            if self.service_name != '/set_entity_state'
            else None
        )
        self._active_cli = self.cli
        self._pending_futures: Dict[str, object] = {}
        self._missing_entities = set()
        self._start_ns: Optional[int] = None
        self._logged_ready = False

        self.timer = self.create_timer(1.0 / max(1.0, self.rate_hz), self._on_timer)
        self.get_logger().info(
            f'target_actor_controller started: trajectory={self.trajectory}, '
            f'target={self.target_entity}, distractor={self.enable_distractor}, '
            f'manage_obstacles={self.manage_obstacles} ({len(self.obstacle_specs)} obs), '
            f'gt_topic={self.gt_topic}'
        )

    def _traj_cmd_cb(self, msg: String) -> None:
        req_traj = msg.data.strip().lower()
        if req_traj in SUPPORTED_TRAJECTORIES:
            self.trajectory = req_traj
            if req_traj == 'multi_target_cross':
                self.enable_distractor = True
            self._start_ns = None
            self.get_logger().info(f'Switched target trajectory to: {self.trajectory}')
        else:
            self.get_logger().warn(
                f"Ignored unknown trajectory '{req_traj}'. Valid: {SUPPORTED_TRAJECTORIES}"
            )

    def _select_service_client(self) -> bool:
        if self._active_cli.service_is_ready():
            return True
        if self.cli.service_is_ready():
            self._active_cli = self.cli
            return True
        if self._fallback_cli is not None and self._fallback_cli.service_is_ready():
            self._active_cli = self._fallback_cli
            return True
        return False

    def _send_entity_state(
        self, name: str, x: float, y: float, z: float, vx: float, vy: float, yaw: float
    ) -> None:
        if name in self._missing_entities:
            return
        prev = self._pending_futures.get(name)
        if prev is not None:
            if not prev.done():
                return
            try:
                res = prev.result()
                if res is not None and not res.success:
                    self._missing_entities.add(name)
                    self.get_logger().warn(
                        f"Entity '{name}' not found in Gazebo; skipping updates for it."
                    )
                    return
            except Exception:
                pass

        req = SetEntityState.Request()
        st = EntityState()
        st.name = name
        st.reference_frame = 'world'
        st.pose.position.x = float(x)
        st.pose.position.y = float(y)
        st.pose.position.z = float(z)
        st.pose.orientation.z = math.sin(0.5 * yaw)
        st.pose.orientation.w = math.cos(0.5 * yaw)
        st.twist.linear.x = float(vx)
        st.twist.linear.y = float(vy)
        req.state = st
        self._pending_futures[name] = self._active_cli.call_async(req)

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        if now_ns <= 0:
            return
        if self._start_ns is None:
            self._start_ns = now_ns

        elapsed = (now_ns - self._start_ns) * 1e-9
        traj_t = max(0.0, elapsed - self.startup_delay_sec)

        tx, ty, tz, tvx, tvy, tyaw = compute_target_pose(
            self.trajectory, traj_t, speed_mps=self.target_speed, z=0.0
        )

        stamp = now.to_msg()
        gt_msg = PoseStamped()
        gt_msg.header.stamp = stamp
        gt_msg.header.frame_id = self.gt_frame_id
        gt_msg.pose.position.x = tx
        gt_msg.pose.position.y = ty
        gt_msg.pose.position.z = tz
        gt_msg.pose.orientation.z = math.sin(0.5 * tyaw)
        gt_msg.pose.orientation.w = math.cos(0.5 * tyaw)
        self.target_gt_pub.publish(gt_msg)

        obs_updates = []
        if self.manage_obstacles or self.enable_distractor:
            obs_msg = PoseArray()
            obs_msg.header.stamp = stamp
            obs_msg.header.frame_id = self.gt_frame_id

            if self.enable_distractor:
                dx, dy, dz, dvx, dvy, dyaw = compute_distractor_pose(
                    self.trajectory, traj_t, speed_mps=self.distractor_speed, z=0.0
                )
                obs_updates.append((self.distractor_entity, dx, dy, dz, dvx, dvy, dyaw))
                dp = Pose()
                dp.position.x = dx
                dp.position.y = dy
                dp.position.z = dz
                dp.orientation.z = math.sin(0.5 * dyaw)
                dp.orientation.w = math.cos(0.5 * dyaw)
                obs_msg.poses.append(dp)

            for spec in self.obstacle_specs:
                ox, oy, oz, ovx, ovy, oyaw = compute_obstacle_pose(spec, elapsed)
                obs_updates.append((str(spec['name']), ox, oy, oz, ovx, ovy, oyaw))
                op = Pose()
                op.position.x = ox
                op.position.y = oy
                op.position.z = oz
                op.orientation.z = math.sin(0.5 * oyaw)
                op.orientation.w = math.cos(0.5 * oyaw)
                obs_msg.poses.append(op)

            self.obstacles_gt_pub.publish(obs_msg)

        if not self._select_service_client():
            return
        if not self._logged_ready:
            self._logged_ready = True
            self.get_logger().info('Connected to Gazebo SetEntityState service.')

        if self.trajectory != 'manual':
            self._send_entity_state(self.target_entity, tx, ty, tz, tvx, tvy, tyaw)
        for name, x, y, z, vx, vy, yaw in obs_updates:
            self._send_entity_state(name, x, y, z, vx, vy, yaw)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TargetActorController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
