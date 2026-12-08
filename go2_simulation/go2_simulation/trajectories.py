"""Deterministic trajectory generators for target actor and dynamic obstacles."""
import math
from typing import Dict, List, Sequence, Tuple
import yaml


SUPPORTED_TRAJECTORIES = (
    'straight',
    'curve',
    'stop_and_go',
    'occlude_pillar',
    'multi_target_cross',
    'static',
    'manual',
)


def _polyline_pose(
    waypoints: Sequence[Tuple[float, float]],
    speed_mps: float,
    t_sec: float,
    z: float = 0.0,
    dwell_sec: float = 0.8,
) -> Tuple[float, float, float, float, float, float]:
    """Traverse a closed or ping-pong polyline at constant speed with smooth dwell."""
    if not waypoints:
        return 2.2, 0.0, z, 0.0, 0.0, 0.0
    if len(waypoints) == 1 or speed_mps <= 1e-6:
        return waypoints[0][0], waypoints[0][1], z, 0.0, 0.0, 0.0

    segments = []
    total_dur = 0.0
    for idx in range(len(waypoints)):
        x0, y0 = waypoints[idx]
        x1, y1 = waypoints[(idx + 1) % len(waypoints)]
        dist = math.hypot(x1 - x0, y1 - y0)
        move_dur = dist / speed_mps if dist > 1e-6 else 0.0
        segments.append((x0, y0, x1, y1, dist, move_dur, dwell_sec))
        total_dur += move_dur + dwell_sec

    if total_dur <= 1e-6:
        return waypoints[0][0], waypoints[0][1], z, 0.0, 0.0, 0.0

    t_mod = t_sec % total_dur
    accum = 0.0
    for x0, y0, x1, y1, dist, move_dur, d_sec in segments:
        if t_mod <= accum + move_dur and move_dur > 1e-6:
            frac = (t_mod - accum) / move_dur
            x = x0 + frac * (x1 - x0)
            y = y0 + frac * (y1 - y0)
            ux = (x1 - x0) / dist
            uy = (y1 - y0) / dist
            vx = ux * speed_mps
            vy = uy * speed_mps
            yaw = math.atan2(uy, ux)
            return x, y, z, vx, vy, yaw
        accum += move_dur
        if t_mod <= accum + d_sec:
            yaw = math.atan2(y1 - y0, x1 - x0) if dist > 1e-6 else 0.0
            return x1, y1, z, 0.0, 0.0, yaw
        accum += d_sec

    x0, y0 = waypoints[0]
    return x0, y0, z, 0.0, 0.0, 0.0


def compute_target_pose(
    trajectory: str,
    t_sec: float,
    speed_mps: float = 0.28,
    z: float = 0.0,
) -> Tuple[float, float, float, float, float, float]:
    """Compute (x, y, z, vx, vy, yaw) for the primary target person at time t_sec."""
    mode = trajectory.strip().lower()
    if mode not in SUPPORTED_TRAJECTORIES:
        raise ValueError(
            f"Unsupported trajectory '{trajectory}'. Expected one of {SUPPORTED_TRAJECTORIES}."
        )
    t = max(0.0, float(t_sec))
    spd = max(0.05, float(speed_mps))

    if mode in ('static', 'manual'):
        return 2.2, 0.0, z, 0.0, 0.0, 0.0

    if mode == 'straight':
        # Straight walk directly ahead of robot (+X) from 2.2 m to 7.2 m, then return.
        return _polyline_pose([(2.2, 0.0), (7.2, 0.0)], speed_mps=spd, t_sec=t, z=z, dwell_sec=1.0)

    if mode == 'curve':
        # Smooth oval arc starting at (2.2, 0.0) curving forward-left and looping cleanly inside arena.
        rx = 2.3
        ry = 1.6
        cx = 4.5
        cy = 0.0
        omega = spd / max(rx, ry)
        theta = omega * t
        x = cx - rx * math.cos(theta)
        y = cy + ry * math.sin(theta)
        vx = rx * omega * math.sin(theta)
        vy = ry * omega * math.cos(theta)
        yaw = math.atan2(vy, vx)
        return x, y, z, vx, vy, yaw

    if mode == 'stop_and_go':
        # Alternating 4.0 s walking (at spd) and 3.0 s stopping along +X, then reversing cleanly.
        walk_dur = 4.0
        stop_dur = 3.0
        step_dist = spd * walk_dur
        legs = 4  # 4 forward steps -> 2.2 + 4*step_dist, then 4 backward steps
        cycle_step = walk_dur + stop_dur
        full_cycle = 2 * legs * cycle_step
        tm = t % full_cycle
        idx = int(tm // cycle_step)
        local_t = tm - idx * cycle_step
        forward = idx < legs
        leg_idx = idx if forward else (idx - legs)
        base_x = 2.2 + (leg_idx * step_dist if forward else (legs - leg_idx) * step_dist)
        sign = 1.0 if forward else -1.0
        if local_t <= walk_dur:
            x = base_x + sign * spd * local_t
            vx = sign * spd
            yaw = 0.0 if forward else math.pi
        else:
            x = base_x + sign * step_dist
            vx = 0.0
            yaw = 0.0 if forward else math.pi
        return x, 0.0, z, vx, 0.0, yaw

    if mode == 'occlude_pillar':
        # Walks clearly visible from (2.2, 0.0), passes behind occlusion wall/pillar at (3.8, 1.35),
        # then emerges clearly on the far side for ReID re-acquisition.
        waypoints = [
            (2.2, 0.0),
            (3.0, 0.8),
            (3.8, 2.35),
            (5.4, 2.0),
            (5.4, 0.2),
            (3.8, -0.5),
        ]
        return _polyline_pose(waypoints, speed_mps=spd, t_sec=t, z=z, dwell_sec=0.6)

    # multi_target_cross
    waypoints = [
        (2.2, -0.35),
        (6.0, 0.35),
        (6.0, -0.35),
        (2.2, 0.35),
    ]
    return _polyline_pose(waypoints, speed_mps=spd, t_sec=t, z=z, dwell_sec=0.6)


def compute_distractor_pose(
    trajectory: str,
    t_sec: float,
    speed_mps: float = 0.32,
    z: float = 0.0,
) -> Tuple[float, float, float, float, float, float]:
    """Compute (x, y, z, vx, vy, yaw) for the distractor person."""
    t = max(0.0, float(t_sec))
    spd = max(0.05, float(speed_mps))
    mode = trajectory.strip().lower()
    if mode == 'multi_target_cross':
        # Crosses laterally between robot and target_person around x=3.3 m.
        waypoints = [(3.3, 2.2), (3.3, -2.2)]
        return _polyline_pose(waypoints, speed_mps=spd, t_sec=t, z=z, dwell_sec=0.8)
    # Default background patrol away from initial target sightline.
    waypoints = [(5.5, 2.8), (8.2, 2.8), (8.2, 1.5), (5.5, 1.5)]
    return _polyline_pose(waypoints, speed_mps=spd * 0.85, t_sec=t, z=z, dwell_sec=0.8)


def load_obstacle_specs(yaml_path: str) -> Dict:
    """Load dynamic obstacle specifications from YAML."""
    with open(yaml_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    if 'obstacles' not in data or not isinstance(data['obstacles'], list):
        raise ValueError(f'Invalid dynamic obstacles YAML (missing obstacles list): {yaml_path}')
    return data


def compute_obstacle_pose(
    spec: Dict,
    t_sec: float,
) -> Tuple[float, float, float, float, float, float]:
    """Compute deterministic (x, y, z, vx, vy, yaw) for sinusoidal dynamic obstacle."""
    cx, cy = float(spec['center'][0]), float(spec['center'][1])
    ax, ay = float(spec['amplitude'][0]), float(spec['amplitude'][1])
    z = float(spec.get('z', 0.5))
    period = float(spec['period'])
    phase = float(spec.get('phase', 0.0))

    if period <= 0.0:
        raise ValueError(f"Obstacle '{spec.get('name')}' period must be > 0, got {period}")

    omega = 2.0 * math.pi / period
    arg = omega * t_sec + phase
    s = math.sin(arg)
    c = math.cos(arg)

    x = cx + ax * s
    y = cy + ay * s
    vx = ax * omega * c
    vy = ay * omega * c
    yaw = math.atan2(vy, vx) if (abs(vx) > 1e-6 or abs(vy) > 1e-6) else 0.0
    return x, y, z, vx, vy, yaw
