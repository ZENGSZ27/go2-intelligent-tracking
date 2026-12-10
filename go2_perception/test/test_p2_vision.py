"""Deterministic optical-unit fixtures; these are not Gazebo/real-world accuracy results."""
import math

import cv2
import numpy as np
import pytest

from go2_perception.p2_vision import Camera, observe, transform_point


CAM = Camera(320, 240, (200., 0., 160., 0., 200., 120., 0., 0., 1.))


def draw(center=(160, 120), z=2., brightness=(220, 220), distractor=False):
    im = np.full((240, 320, 3), 18, np.uint8)
    w = round(200 * .5 / z)
    h = round(200 * .3 / z)
    x, y = center[0]-w//2, center[1]-h//2
    for i, v in enumerate(np.linspace(*brightness, w).astype(np.uint8)):
        im[y:y+h, x+i] = (v, 5, v)
    if distractor:
        cv2.rectangle(im, (15, 25), (55, 49), (180, 0, 180), -1)
    return im


@pytest.mark.parametrize('light', [(245, 245), (62, 62), (65, 230)])
@pytest.mark.parametrize('z', [1., 2., 4.])
def test_lighting_range(light, z):
    result, why = observe(draw(z=z, brightness=light), CAM)
    assert why == 'valid'
    assert result.optical_xyz[2] == pytest.approx(z, rel=.025)


def test_ambiguous_absent_and_clipped():
    assert observe(draw(distractor=True), CAM) == (None, 'ambiguous')
    assert observe(np.zeros((240, 320, 3), np.uint8), CAM) == (None, 'not_found')
    assert observe(draw(center=(25, 120)), CAM) == (None, 'clipped')
    green = draw()[:, :, ::-1].copy()
    green[:, :, 1] = 255
    assert observe(green, CAM)[0] is None


def test_calibration_and_obliquity():
    for c in (Camera(100, 240, CAM.k), Camera(320, 240, (0.,)*9), Camera(320, 240, CAM.k, (), 'fisheye'),
              Camera(320, 240, CAM.k, (float('nan'),)*5)):
        assert observe(draw(), c)[0] is None
    im = np.zeros((240, 320, 3), dtype=np.uint8)
    cv2.circle(im, (160,120), 15, (255,0,255), -1)
    assert observe(im, CAM)[0] is None
    distortion = Camera(320, 240, CAM.k, (.12, -.025, 0., 0., 0.))
    assert observe(draw(center=(90,110)), distortion)[0] is not None


def test_signed_bearing_after_optical_to_base():
    # optical right maps to minus base Y; include camera origin in base range.
    q = (-.5, .5, -.5, .5)
    for u, sign in [(110, 1), (230, -1)]:
        obs, _ = observe(draw(center=(u, 120)), CAM)
        x, y, _ = transform_point(obs.optical_xyz, (.32, 0., .4), q)
        assert x == pytest.approx(2.32)
        assert math.atan2(y, x) * sign > 0
    with pytest.raises(ValueError):
        transform_point((0,0,1), (0,0,0), (0,0,0,0))
