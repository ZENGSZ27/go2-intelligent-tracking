"""Camera-only, ROS-independent, per-frame observations for the indoor upright-person pilot.

Range is an interval, not a monocular depth measurement. The documented operating
domain is an unobscured upright adult, with apparent standing height 1.15..2.20 m.
Allow detector endpoint error of 12% of box height on EACH end. Outside that domain
the operator must not use this pilot as an identity source.
"""
from dataclasses import dataclass
import math

from go2_perception.identity_motion_guard import CameraPose2, RayObservation


@dataclass(frozen=True)
class OpticalTransform:
    x: float
    y: float
    q: tuple  # normalized (x,y,z,w), optical to odom
    stamp_ns: int


# Limit both transport retention and per-exposure projection work. The native
# simulator scanner has 360x16 returns; larger / malformed packets abstain.
MAX_CLOUD_POINTS = 32768
MAX_CLOUD_BYTES = 2 * 1024 * 1024
MAX_CLOUD_AGE_NS = 120000000


def select_cloud(samples, image_ns):
    eligible = [(ns,msg) for ns,msg in samples if 0 < ns <= image_ns
                and image_ns-ns <= MAX_CLOUD_AGE_NS]
    return max(eligible, key=lambda item: item[0], default=None)


def unpack_xyz(msg):
    """Read scalar FLOAT32 x/y/z fields, honoring row padding, byte order and stride."""
    import numpy as np
    w,h,step,row = msg.width,msg.height,msg.point_step,msg.row_step
    if (w <= 0 or h <= 0 or w*h > MAX_CLOUD_POINTS or step < 12 or row < w*step
            or h*row != len(msg.data) or len(msg.data) > MAX_CLOUD_BYTES or len(msg.fields) > 32):
        return None
    cols = []
    offsets = []
    for name in ('x','y','z'):
        fields = [f for f in msg.fields if f.name == name]
        if len(fields) != 1:
            return None
        f = fields[0]
        if f.datatype != 7 or f.count != 1 or not 0 <= f.offset <= step-4:
            return None
        if any(abs(f.offset-old)<4 for old in offsets):
            return None
        offsets.append(f.offset)
        cols.append(np.ndarray((h,w),dtype='>f4' if msg.is_bigendian else '<f4',
                               buffer=msg.data,offset=f.offset,strides=(row,step)).ravel())
    return np.column_stack(cols)


def transform_xyz(xyz,q,translation):
    import numpy as np
    if len(q) != 4 or not all(math.isfinite(v) for v in (*q,*translation)):
        return None
    x,y,z,w = q
    if abs(sum(v*v for v in q)-1.) > .001:
        return None
    rot = np.array(((1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)),
                    (2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)),
                    (2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y))))
    finite = xyz[np.isfinite(xyz).all(axis=1)]
    return finite @ rot.T + translation


class FrameMotionContext:
    def __init__(self, stamp_ns, intrinsics, read_pose, clock_ns, limits, read_cloud=None, on_event=None):
        self.stamp_ns, self.intrinsics = stamp_ns, intrinsics
        self._read_pose, self._clock_ns, self.limits = read_pose, clock_ns, limits
        self._on_event = on_event
        self._read_cloud = read_cloud
        self._cloud_sampled = False
        self._cloud_sample = None
        self._sampled = False
        self._transform = None

    @property
    def lidar_stamp_ns(self):
        return self._cloud_sample[1] if self._cloud_sample is not None else None

    @property
    def lidar_corroboration_enabled(self):
        return self._read_cloud is not None

    def lidar_observation_for_bbox(self, bbox, bearing):
        # Deliberately separate from normal visual continuation. Geometry and
        # visual plausibility must already be valid; no visual range fallback.
        if not self.lidar_corroboration_enabled:
            return None
        visual = self.observation_for_bbox(bbox,bearing)
        if visual is None:
            if self._on_event:
                self._on_event("bbox_visual_invalid")
            return None
        if not self._cloud_sampled:
            self._cloud_sample = self._read_cloud()
            self._cloud_sampled = True
        if self._cloud_sample is None:
            return None
        xyz, cloud_ns = self._cloud_sample
        age_ns = self.stamp_ns-cloud_ns
        if cloud_ns <= 0 or not 0 <= age_ns <= MAX_CLOUD_AGE_NS:
            if self._on_event:
                self._on_event("bbox_cloud_age")
            return None
        from go2_perception.reacquire_depth import estimate_lidar_slant
        x,y,z,w = self._transform.q
        up = (2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y))
        dt = age_ns*1e-9
        # An independent broad visual-size prior can exclude clearly distant
        # background, never stand in for the LiDAR return. Convert from the
        # image-time subject centre to the reflecting surface at cloud time.
        margin = .30 + self.limits.max_target_speed_mps*dt
        v_lo, v_hi = visual.range_bounds_m
        prior = (max(1e-6, v_lo-margin), v_hi+margin)
        if self._on_event:
            self._on_event("bounded_surface_query")
        bounds = estimate_lidar_slant(xyz,bbox,self.intrinsics,up_optical=up,
                                      age_s=dt,max_age_s=MAX_CLOUD_AGE_NS*1e-9,plausible_slant_m=prior,
                                      **({"on_reject": self._on_event} if self._on_event else {}))
        if bounds is None:
            if self._on_event:
                self._on_event("cluster_abstain")
            return None
        # TF ego compensation aligns the sensors, not the moving subject.
        # 30 cm additional centre-to-visible-torso-surface allowance, indoor pilot.
        lo, hi = bounds[0]-margin, bounds[1]+margin
        if not (math.isfinite(lo) and math.isfinite(hi) and 0. < lo <= hi):
            return None
        if self._on_event:
            self._on_event("cluster_accepted")
        return RayObservation(self.stamp_ns,visual.pose,visual.bearing_rad,(lo,hi))

    @property
    def now_ns(self):
        return self._clock_ns()

    def observation_for_bbox(self, bbox, bearing):
        k = self.intrinsics
        if k is None or not math.isfinite(bearing) or len(bbox) != 4:
            return None
        l,t,r,b = map(float, bbox)
        # An upright person with extended arms can be wider than tall. Aspect
        # is a gross partial/merged-box sanity check, not an identity cue.
        if not (1 < l < r < k.width-2 and 1 < t < b < k.height-2
                and b-t >= 12 and .10 <= (r-l)/(b-t) <= 1.6):
            return None
        if not self._sampled:
            self._transform = self._read_pose()
            self._sampled = True
        p = self._transform
        if p is None:
            return None
        qx,qy,qz,qw = p.q
        if not all(math.isfinite(a) for a in (*p.q,p.x,p.y)) or abs(sum(a*a for a in p.q)-1) > .001:
            return None
        # Columns of R(odom <- optical); optical +Z is forward, +X right.
        f = (2*(qx*qz+qw*qy), 2*(qy*qz-qw*qx), 1-2*(qx*qx+qy*qy))
        right = (1-2*(qy*qy+qz*qz),2*(qx*qy+qw*qz),2*(qx*qz-qw*qy))
        down = (2*(qx*qy-qw*qz),1-2*(qx*qx+qz*qz),2*(qy*qz+qw*qx))
        if math.hypot(*f[:2]) < .95 or down[2] > -.95:
            return None
        u = ((l+r)/2-k.cx)/k.fx
        def ray(v):
            v = (v-k.cy)/k.fy
            return [fa+u*ra+v*da for fa,ra,da in zip(f,right,down)]
        def elevation_slope(v):
            x,y,z = ray(v)
            return z/max(1e-12,math.hypot(x,y))
        pad = max(2., .12*(b-t))
        min_slope = elevation_slope(t+pad)-elevation_slope(b-pad)
        max_slope = elevation_slope(t-pad)-elevation_slope(b+pad)
        if not 0 < min_slope <= max_slope:
            return None
        x,y,_ = ray((t+b)/2)
        yaw = math.atan2(f[1],f[0])
        az = math.remainder(math.atan2(y,x)-yaw,2*math.pi)
        pose = CameraPose2(p.x,p.y,yaw,p.stamp_ns)
        return RayObservation(self.stamp_ns,pose,az,(1.15/max_slope,2.20/min_slope))
