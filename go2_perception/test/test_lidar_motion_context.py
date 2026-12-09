import struct
from types import SimpleNamespace as S

import numpy as np
import pytest

from go2_perception.frame_motion_context import (FrameMotionContext,OpticalTransform,
    MAX_CLOUD_AGE_NS,select_cloud,transform_xyz,unpack_xyz)


def test_select_source_stamp_not_receipt_order():
    t=500000000
    samples=[(t-10,'near'),(t+1,'future'),(t-17,'other')]
    assert select_cloud(samples,t)==(t-10,'near')
    assert select_cloud([(t-MAX_CLOUD_AGE_NS-1,'stale'),(t+1,'future')],t) is None


@pytest.mark.parametrize('endian', ['>','<'])
def test_cloud_layout_and_transform(endian):
    data=bytearray(40)
    for i in (0,1):
        struct.pack_into(endian+'fff', data, i*20, 1+i,3+i,2+i)
    fields=[S(name=n,offset=o,count=1,datatype=7) for n,o in [('x',0),('z',4),('y',8)]]
    m=S(width=1,height=2,point_step=16,row_step=20,is_bigendian=endian=='>',fields=fields,data=data)
    xyz=unpack_xyz(m)
    assert np.allclose(xyz,[[1,2,3],[2,3,4]])
    assert np.allclose(transform_xyz(xyz,(0,0,1,0),(2,9,-3)),[[1,7,0],[0,6,1]])
    m.row_step=100
    assert unpack_xyz(m) is None


def test_independent_lidar_no_visual_fallback_and_age_budget(monkeypatch):
    from go2_perception import reacquire_depth
    k=S(width=640,height=480,fx=400.,fy=400.,cx=320.,cy=240.)
    ns=200000000
    pose=OpticalTransform(2.,3.,(-.5,.5,-.5,.5),ns)
    bbox=(200,120,255,300)
    def context(read):
        return FrameMotionContext(ns,k,lambda:pose,lambda:ns,S(max_target_speed_mps=1.),read)
    c=context(None)
    assert not c.lidar_corroboration_enabled and c.lidar_observation_for_bbox(bbox,0.) is None
    assert c.observation_for_bbox(bbox,0.) is not None
    seen=[]
    def estimate(x,b,i,*,up_optical,age_s,max_age_s,plausible_slant_m):
        visual = c.observation_for_bbox(b,0.).range_bounds_m
        assert plausible_slant_m == pytest.approx((visual[0]-.35,visual[1]+.35))
        seen.append(up_optical)
        assert age_s == pytest.approx(.05)
        return 2.,2.5
    monkeypatch.setattr(reacquire_depth,'estimate_lidar_slant',estimate)
    reads=[]
    def read():
        reads.append(1)
        return np.zeros((0,3)), ns-50000000
    c=context(read)
    assert c.lidar_stamp_ns is None
    for _ in range(2):
        got=c.lidar_observation_for_bbox(bbox,0.)
        assert got.range_bounds_m == pytest.approx((1.65,2.85))
        assert got.stamp_ns == ns and c.lidar_stamp_ns == ns-50000000
    assert reads == [1] and np.allclose(seen,[[0,-1,0]]*2)
    c=context(lambda:(None,ns+1))
    assert c.lidar_observation_for_bbox(bbox,0.) is None


def test_no_supported_cloud_cluster_never_falls_back_to_size_prior():
    k=S(width=640,height=480,fx=400.,fy=400.,cx=320.,cy=240.)
    pose=OpticalTransform(2.,3.,(-.5,.5,-.5,.5),100)
    reasons=[]
    c=FrameMotionContext(100,k,lambda:pose,lambda:100,S(max_target_speed_mps=.65),
                         lambda:(np.empty((0,3)),100),reasons.append)
    assert c.observation_for_bbox((220,120,300,300),0.) is not None
    assert c.lidar_observation_for_bbox((220,120,300,300),0.) is None
    assert 'bounded_surface_query' in reasons and 'cluster_abstain' in reasons
