import numpy as np
import pytest

from go2_perception.geometry import CameraIntrinsics
from go2_perception.reacquire_depth import estimate_lidar_slant

K = CameraIntrinsics(640, 480, 360., 360., 320., 240., 1.4)
BOX = (240., 120., 400., 360.)


def cloud(box=BOX, depth=3., curved=True):
    x,y,r,b = box
    u,v = np.meshgrid([.20,.32,.44,.56,.68,.80], [.24,.34,.48,.60])
    z = depth + (.12*((u-.5)/.3)**2 if curved else u*0)
    return np.stack(((x+u*(r-x)-K.cx)*z/K.fx,
                     (y+v*(b-y)-K.cy)*z/K.fy,z), axis=-1).reshape(-1,3)


def estimate(p, box=BOX, **kw):
    defaults = dict(up_optical=(0.,-1.,0.), age_s=.02, max_age_s=.06)
    return estimate_lidar_slant(p, box, K, **{**defaults, **kw})


def test_two_separate_boxes_do_not_mix_ranges():
    other = (405., 120., 510., 360.)
    p = np.vstack((cloud(), cloud(other, 5.)))
    a,b = estimate(p),estimate(p,other)
    assert a is not None and b is not None and a[1] < b[0]


def test_slant_is_horizontal_from_camera_not_z_or_3d():
    up = np.array([.1,-.92,.38])
    up /= np.linalg.norm(up)
    p = cloud()
    core = p.reshape(4,6,3)[:,1:5,:].reshape(-1,3)
    xy = np.linalg.norm(core-(core@up)[:,None]*up,axis=1)
    assert estimate(p,up_optical=up) == pytest.approx((min(xy)-.10,max(xy)+.10))


def test_multiple_layers_and_small_occluder_abstain():
    for extra in (cloud(depth=4.),cloud(depth=2.)[2:3]):
        assert estimate(np.vstack((cloud(),extra))) is None


def test_plane_and_single_elevation_and_repeated_ray_abstain():
    assert estimate(cloud(curved=False)) is None
    assert estimate(cloud()[:6]) is None
    assert estimate(np.repeat(cloud()[:1],100,axis=0)) is None


@pytest.mark.parametrize("kw", [dict(age_s=.07),dict(age_s=-.1),
    dict(age_s=None),dict(max_age_s=np.inf),dict(up_optical=(0,0,0)),
    dict(up_optical=None)])
def test_invalid_metadata(kw):
    assert estimate(cloud(),**kw) is None


def test_bad_intrinsics_points_or_cropped_box():
    assert estimate_lidar_slant(cloud(),BOX,None,up_optical=(0,-1,0),age_s=0,max_age_s=.1) is None
    assert estimate(None) is None
    assert estimate(np.full((20,3),np.nan)) is None
    assert estimate(cloud(),(-5,0,90,80)) is None


def test_prior_removes_only_separated_far_background():
    a = cloud()
    b = cloud(depth=7.)
    assert estimate(np.vstack((b,a)), plausible_slant_m=(2.,4.)) == estimate(a)
    assert estimate(b, plausible_slant_m=(2.,4.)) is None
    assert estimate(np.vstack((b,a))) is None


@pytest.mark.parametrize("extra", [cloud(depth=2.4), cloud(depth=1.)[2:3],
    cloud(depth=4.05)[2:3]])
def test_prior_never_selects_nearest_or_ignores_foreground(extra):
    assert estimate(np.vstack((cloud(),extra)), plausible_slant_m=(2.,4.2)) is None


def test_selected_layer_alone_must_span_bands():
    assert estimate(np.vstack((cloud()[:6],cloud(depth=8.))),
                    plausible_slant_m=(2.,4.)) is None


@pytest.mark.parametrize("prior", [(4,2), (0,4), (2,np.inf), [1], "bad"])
def test_invalid_prior_rejected(prior):
    assert estimate(cloud(),plausible_slant_m=prior) is None


def test_wide_arm_silhouette_gaps_do_not_define_torso_range():
    torso = cloud()
    side = cloud(depth=3.8).reshape(4,6,3)[:,[0,5],:].reshape(-1,3)
    assert estimate(np.vstack((torso,side)),plausible_slant_m=(2,5)) == estimate(torso)
    center = cloud(depth=3.8).reshape(4,6,3)[:,[2,3],:].reshape(-1,3)
    assert estimate(np.vstack((torso,side,center)),plausible_slant_m=(2,5)) is None
