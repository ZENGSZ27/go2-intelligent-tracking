#!/usr/bin/env python3
"""Standalone deterministic dynamic obstacle manager for Go2 simulation worlds."""
import math
import os
from typing import Dict, List, Optional

from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Pose, PoseArray
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from go2_simulation.trajectories import compute_obstacle_pose, load_obstacle_specs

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


class DynamicObstacleManager(Node):
    """Moves named Gazebo dynamic obstacles along scripted trajectories and publishes ground truth."""

    def __init__(self):
        super().__init__('dynamic_obstacle_manager')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('service_name', '/gazebo/set_entity_state')
        self.declare_parameter('gt_topic', '/sim/obstacles_gt')
        self.declare_parameter('obstacles_yaml', '')
        self.declare_parameter('phase_offset_sec', 0.0)

        yaml_param = str(self.get_parameter('obstacles_yaml').value).strip()
        yaml_path = yaml_param if yaml_param else default_obstacles_yaml_path()
        cfg = load_obstacle_specs(yaml_path)

        self.specs: List[Dict] = cfg['obstacles']
        self.rate_hz = float(self.get_parameter('rate_hz').value or cfg.get('rate_hz', 20.0))
        self.service_name = str(
            self.get_parameter('service_name').value or cfg.get('service_name', '/gazebo/set_entity_state')
        )
        self.gt_topic = str(
            self.get_parameter('gt_topic').value or cfg.get('gt_topic', '/sim/obstacles_gt')
        )
        self.phase_offset_sec = float(self.get_parameter('phase_offset_sec').value or 0.0)

        self.gt_pub = self.create_publisher(PoseArray, self.gt_topic, 10)
        self.cli = self.create_client(SetEntityState, self.service_name)
        self._fallback_cli = (
            self.create_client(SetEntityState, '/set_entity_state')
            if self.service_name != '/set_entity_state'
            else None
        )
        self._active_cli = self.cli
        self._pending_futures: Dict[str, object] = {}
        self._start_ns: Optional[int] = None

        self.timer = self.create_timer(1.0 / max(1.0, self.rate_hz), self._on_timer)
        self.get_logger().info(
            f'dynamic_obstacle_manager initialized ({len(self.specs)} obstacles) -> {self.gt_topic}'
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

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        if now_ns <= 0:
            return
        if self._start_ns is None:
            self._start_ns = now_ns
        t_sec = (now_ns - self._start_ns) * 1e-9 + self.phase_offset_sec

        pose_array = PoseArray()
        pose_array.header.stamp = now.to_msg()
        pose_array.header.frame_id = 'world'
        states = []
        for spec in self.specs:
            x, y, z, vx, vy, yaw = compute_obstacle_pose(spec, t_sec)
            states.append((str(spec['name']), x, y, z, vx, vy, yaw))
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = z
            pose.orientation.z = math.sin(0.5 * yaw)
            pose.orientation.w = math.cos(0.5 * yaw)
            pose_array.poses.append(pose)
        self.gt_pub.publish(pose_array)

        if not self._select_service_client():
            return

        for name, x, y, z, vx, vy, yaw in states:
            prev = self._pending_futures.get(name)
            if prev is not None and not prev.done():
                continue
            req = SetEntityState.Request()
            st = EntityState()
            st.name = name
            st.reference_frame = 'world'
            st.pose.position.x = x
            st.pose.position.y = y
            st.pose.position.z = z
            st.pose.orientation.z = math.sin(0.5 * yaw)
            st.pose.orientation.w = math.cos(0.5 * yaw)
            st.twist.linear.x = vx
            st.twist.linear.y = vy
            req.state = st
            self._pending_futures[name] = self._active_cli.call_async(req)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DynamicObstacleManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
