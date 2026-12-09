import math
from types import SimpleNamespace

from go2_perception.frame_motion_context import FrameMotionContext, OpticalTransform


def make(transform=True, intr=True):
    k = SimpleNamespace(width=640,height=480,fx=400.,fy=400.,cx=320.,cy=240.)
    pose = OpticalTransform(2.,3.,(-.5,.5,-.5,.5),100)
    reads = []
    def get():
        reads.append(1)
        return pose if transform else None
    return FrameMotionContext(100,k if intr else None,get,lambda: 101,object()),reads


def test_level_camera_transforms_left_and_conservative_radial_range():
    ctx,reads = make()
    for x in (320.,240.,400.):
        bearing = math.atan((320.-x)/400.)
        # Upright 1.7 m tall, at constant optical depth 4 m.
        obs = ctx.observation_for_bbox((x-20,130,x+20,300),bearing)
        assert abs(obs.bearing_rad-bearing)<1e-9
        assert (obs.pose.x,obs.pose.y,obs.pose.yaw,obs.pose.stamp_ns)==(2.,3.,0.,100)
        assert obs.range_bounds_m[0] < 4./math.cos(bearing) < obs.range_bounds_m[1]
    assert reads == [1]


def test_clipped_degenerate_uncalibrated_and_missing_tf_fail_closed():
    ctx,reads = make()
    for bbox in [(0,10,40,150),(200,10,350,20),(220,10,230,479),(220,float('nan'),230,120)]:
        assert ctx.observation_for_bbox(bbox,0.) is None
    assert reads == []
    for ctx,_ in (make(False),make(intr=False)):
        assert ctx.observation_for_bbox((200,120,255,300),0.) is None


def test_upright_full_body_with_outstretched_arms():
    ctx,_ = make()
    for width in (80.,120.):
        assert ctx.observation_for_bbox((320-width/2,140,320+width/2,240),0.) is not None
    assert ctx.observation_for_bbox((230.,140,410.,240),0.) is None
