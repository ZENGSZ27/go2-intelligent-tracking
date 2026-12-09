import importlib
import importlib.util
import pytest


def api():
    assert importlib.util.find_spec('go2_tests.v2_observation_time') is not None
    return importlib.import_module('go2_tests.v2_observation_time')


def test_image_identity_uses_acquisition_pose_instead_of_current_robot_yaw():
    m = api()
    history = [(1.00, {'robot_yaw': 0.}), (1.10, {'robot_yaw': .3})]
    stamp, pose = m.pose_at_image(history, 1.01)
    assert stamp == 1.00 and pose['robot_yaw'] == 0.


def test_missing_timestamp_coverage_cannot_count_as_a_verified_identity():
    m = api()
    with pytest.raises(ValueError, match='coverage'):
        m.pose_at_image([(1., {})], 1.2)
