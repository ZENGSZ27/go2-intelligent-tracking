"""Authoritative cross-package contracts and SDF/geometry helpers for go2_tests."""
from __future__ import annotations

from dataclasses import dataclass
import math
import os
from typing import Dict, List, Sequence, Tuple
import xml.etree.ElementTree as ET


WORKSPACE_PACKAGES: Tuple[str, ...] = (
    'go2_interfaces',
    'go2_description',
    'go2_driver',
    'go2_simulation',
    'go2_perception',
    'go2_fusion',
    'go2_control',
    'go2_navigation',
    'go2_behavior',
    'go2_safety',
    'go2_interaction',
    'go2_dashboard',
    'go2_bringup',
    'go2_tests',
)

CANONICAL_FRAMES: Dict[str, str] = {
    'map': 'map',
    'odom': 'odom',
    'base_footprint': 'base_footprint',
    'base': 'base',
    'lidar': 'utlidar_lidar',
    'camera': 'camera_link',
    'camera_optical': 'camera_optical_frame',
    'imu': 'imu_link',
}

CANONICAL_TOPICS: Dict[str, str] = {
    'camera_image': '/camera/image_raw',
    'camera_info': '/camera/camera_info',
    'lidar_points': '/lidar/points',
    'scan': '/scan',
    'imu': '/imu/data',
    'odom': '/odom',
    'detections': '/perception/detections',
    'target': '/perception/target',
    'gesture': '/perception/gesture',
    'tracking_cmd': '/tracking/cmd_vel',
    'planning_cmd': '/planning/cmd_vel',
    'control_cmd': '/control/cmd_vel',
    'authorized_cmd': '/cmd_vel',
    'behavior_state': '/behavior/state',
    'safety_status': '/safety/status',
    'dashboard_metrics': '/dashboard/metrics',
    'sim_backend_cmd': '/go2/cmd_vel_backend',
}

CANONICAL_SERVICES: Dict[str, str] = {
    'set_target_lock': '/behavior/set_target_lock',
    'set_tracking_mode': '/behavior/set_tracking_mode',
    'safety_estop': '/safety/estop',
}

# Expected URDF extrinsics from ARCHITECTURE_SPEC.md Section 4.2
NOMINAL_SENSOR_JOINTS: Dict[str, Dict[str, Tuple[float, float, float]]] = {
    'imu_joint': {
        'parent': 'base',
        'child': 'imu_link',
        'xyz': (-0.02557, 0.0, 0.04232),
        'rpy': (0.0, 0.0, 0.0),
    },
    'radar_joint': {
        'parent': 'base',
        'child': 'radar',
        'xyz': (0.28945, 0.0, -0.046825),
        'rpy': (0.0, 2.8782, 0.0),
    },
    'front_camera_joint': {
        'parent': 'base',
        'child': 'camera_link',
        'xyz': (0.32715, -0.00003, 0.04297),
        'rpy': (0.0, -0.24, 0.0),
    },
    'camera_optical_joint': {
        'parent': 'camera_link',
        'child': 'camera_optical_frame',
        'xyz': (0.0, 0.0, 0.0),
        'rpy': (-math.pi / 2.0, 0.0, -math.pi / 2.0),
    },
}


@dataclass(frozen=True)
class StaticObstacle2D:
    """2D obstacle footprint parsed from a Gazebo SDF world file."""

    name: str
    shape: str  # 'box' | 'cylinder'
    x: float
    y: float
    yaw: float
    sx: float  # box length X or cylinder diameter
    sy: float  # box length Y or cylinder diameter
    radius: float  # cylinder radius (0 for box)


def parse_static_obstacles_from_world(world_path: str) -> List[StaticObstacle2D]:
    """Parse static box/cylinder models (excluding ground_plane and walls) from an SDF world."""
    if not os.path.isfile(world_path):
        raise FileNotFoundError(f'World file not found: {world_path}')
    tree = ET.parse(world_path)
    root = tree.getroot()
    world_el = root.find('world')
    if world_el is None:
        return []

    obstacles: List[StaticObstacle2D] = []
    for model in world_el.findall('model'):
        name = model.attrib.get('name', '').strip()
        if not name or name == 'ground_plane':
            continue
        static_el = model.find('static')
        is_static = static_el is not None and (static_el.text or '').strip().lower() in ('1', 'true')
        if not is_static:
            continue

        pose_el = model.find('pose')
        pose_vals = [float(v) for v in (pose_el.text or '0 0 0 0 0 0').split()] if pose_el is not None else [0.0] * 6
        while len(pose_vals) < 6:
            pose_vals.append(0.0)
        mx, my, _mz, _mr, _mp, myaw = pose_vals[:6]

        for link in model.findall('link'):
            for col in link.findall('collision'):
                geom = col.find('geometry')
                if geom is None:
                    continue
                box = geom.find('box')
                if box is not None:
                    size_txt = (box.findtext('size') or '0 0 0').split()
                    sx, sy = float(size_txt[0]), float(size_txt[1])
                    obstacles.append(
                        StaticObstacle2D(
                            name=name,
                            shape='box',
                            x=mx,
                            y=my,
                            yaw=myaw,
                            sx=sx,
                            sy=sy,
                            radius=0.0,
                        )
                    )
                    continue
                cyl = geom.find('cylinder')
                if cyl is not None:
                    rad = float(cyl.findtext('radius') or '0')
                    obstacles.append(
                        StaticObstacle2D(
                            name=name,
                            shape='cylinder',
                            x=mx,
                            y=my,
                            yaw=myaw,
                            sx=2.0 * rad,
                            sy=2.0 * rad,
                            radius=rad,
                        )
                    )
    return obstacles


def point_to_obstacle_distance(px: float, py: float, obs: StaticObstacle2D) -> float:
    """Return signed 2D distance from point (px, py) to obstacle boundary (<=0 means inside)."""
    dx = px - obs.x
    dy = py - obs.y
    if obs.shape == 'cylinder':
        return math.hypot(dx, dy) - obs.radius
    c = math.cos(-obs.yaw)
    s = math.sin(-obs.yaw)
    lx = dx * c - dy * s
    ly = dx * s + dy * c
    hx = 0.5 * obs.sx
    hy = 0.5 * obs.sy
    qx = abs(lx) - hx
    qy = abs(ly) - hy
    out_dist = math.hypot(max(qx, 0.0), max(qy, 0.0))
    in_dist = min(max(qx, qy), 0.0)
    return out_dist + in_dist


def robot_clearance_to_obstacles(
    rx: float,
    ry: float,
    ryaw: float,
    static_obstacles: Sequence[StaticObstacle2D],
    dynamic_circles: Sequence[Tuple[float, float, float]] = (),
    robot_circle_offsets: Tuple[float, ...] = (-0.16, 0.16),
    robot_circle_radius: float = 0.20,
) -> float:
    """Compute minimum surface clearance (m) from Go2 dual-circle footprint to all obstacles."""
    min_clear = float('inf')
    c = math.cos(ryaw)
    s = math.sin(ryaw)
    for offset_x in robot_circle_offsets:
        cx = rx + offset_x * c
        cy = ry + offset_x * s
        for obs in static_obstacles:
            d = point_to_obstacle_distance(cx, cy, obs) - robot_circle_radius
            if d < min_clear:
                min_clear = d
        for dx_o, dy_o, r_o in dynamic_circles:
            d = math.hypot(cx - dx_o, cy - dy_o) - (robot_circle_radius + r_o)
            if d < min_clear:
                min_clear = d
    return min_clear


def make_hand_landmarks(
    extended_tips: Sequence[int] = (),
    thumb_pos: Tuple[float, float] = (0.48, 0.69),
    index_tip: Tuple[float, float] = (0.50, 0.54),
) -> List[List[float]]:
    """Build 21 normalized [x, y] hand landmarks compatible with go2_interaction/gesture_node."""
    pts: List[List[float]] = [[0.50, 0.72] for _ in range(21)]
    pts[0] = [0.50, 0.80]
    pts[2] = [0.45, 0.74]
    pts[5] = [0.50, 0.68]
    pts[4] = [float(thumb_pos[0]), float(thumb_pos[1])] if 4 in extended_tips else [0.48, 0.69]
    pts[8] = [float(index_tip[0]), float(index_tip[1])] if 8 in extended_tips else [0.50, 0.70]
    for tip in (12, 16, 20):
        pts[tip] = [0.50, 0.54] if tip in extended_tips else [0.50, 0.70]
    return pts
