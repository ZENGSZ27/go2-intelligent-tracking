"""Independent planar collision geometry for V2 evidence, using actual Gazebo poses."""
from dataclasses import dataclass
import math
from typing import Union


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.x, self.y, self.yaw)):
            raise ValueError('Pose must be finite')


@dataclass(frozen=True)
class Box2D:
    half_x: float
    half_y: float

    def __post_init__(self):
        if not all(math.isfinite(v) and v > 0. for v in (self.half_x, self.half_y)):
            raise ValueError('Box dimensions must be finite and positive')


@dataclass(frozen=True)
class Circle2D:
    radius: float

    def __post_init__(self):
        if not math.isfinite(self.radius) or self.radius <= 0.:
            raise ValueError('Circle radius must be finite and positive')


Shape2D = Union[Box2D, Circle2D]


def _corners(pose: Pose2D, box: Box2D):
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return [(pose.x + c * x - s * y, pose.y + s * x + c * y)
            for x, y in ((-box.half_x, -box.half_y), (box.half_x, -box.half_y),
                         (box.half_x, box.half_y), (-box.half_x, box.half_y))]


def _point_segment_distance(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    fraction = max(0., min(1., ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - fraction * dx, p[1] - a[1] - fraction * dy)


def clearance(robot_pose: Pose2D, robot_box: Box2D,
              obstacle_pose: Pose2D, shape: Shape2D) -> float:
    """Signed surface gap: negative overlap, zero touching, positive separation.

    For separated boxes use Euclidean edge distance, not a separating-axis gap
    or center/radius approximation. For overlapping boxes return signed SAT
    penetration; its sign is the collision test.
    """
    if isinstance(shape, Circle2D):
        dx, dy = obstacle_pose.x - robot_pose.x, obstacle_pose.y - robot_pose.y
        c, s = math.cos(robot_pose.yaw), math.sin(robot_pose.yaw)
        qx = abs(c * dx + s * dy) - robot_box.half_x
        qy = abs(-s * dx + c * dy) - robot_box.half_y
        point_gap = math.hypot(max(qx, 0.), max(qy, 0.)) + min(max(qx, qy), 0.)
        return point_gap - shape.radius
    if not isinstance(shape, Box2D):
        raise TypeError('Unsupported obstacle shape')
    a, b = _corners(robot_pose, robot_box), _corners(obstacle_pose, shape)
    gaps = []
    for yaw in (robot_pose.yaw, obstacle_pose.yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        for axis in ((c, s), (-s, c)):
            aa = [p[0] * axis[0] + p[1] * axis[1] for p in a]
            bb = [p[0] * axis[0] + p[1] * axis[1] for p in b]
            gaps.append(max(min(bb) - max(aa), min(aa) - max(bb)))
    if max(gaps) <= 0.:
        return max(gaps)
    return min(_point_segment_distance(p, edge[i], edge[(i + 1) % 4])
               for points, edge in ((a, b), (b, a)) for p in points for i in range(4))


def swept_clearance_lower_bound(gap0: float, gap1: float,
                               robot0: Pose2D, robot1: Pose2D,
                               obstacle0: Pose2D, obstacle1: Pose2D,
                               robot_box: Box2D, shape: Shape2D) -> float:
    """Conservative bound under linear pose interpolation between actual samples.

    Translation plus bounding-radius angular travel bounds the Hausdorff
    displacement. Every interpolated point is at most half that total travel
    from one endpoint. The bound is reported separately from sampled minimums.
    """
    if not math.isfinite(gap0) or not math.isfinite(gap1):
        raise ValueError('Sample gaps must be finite')

    def travel(a, b, radius):
        angle = math.atan2(math.sin(b.yaw - a.yaw), math.cos(b.yaw - a.yaw))
        return math.hypot(b.x - a.x, b.y - a.y) + radius * abs(angle)

    rr = math.hypot(robot_box.half_x, robot_box.half_y)
    obstacle_radius = math.hypot(shape.half_x, shape.half_y) if isinstance(shape, Box2D) else 0.
    total = travel(robot0, robot1, rr) + travel(obstacle0, obstacle1, obstacle_radius)
    return min(gap0, gap1) - .5 * total
