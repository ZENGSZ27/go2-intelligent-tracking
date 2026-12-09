"""Verify that the panel never combines vertical insertion/removal and XY travel."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path


def sequencer():
    script = Path(__file__).resolve().parents[2] / 'go2_simulation/scripts/v2_scenario_controller.py'
    spec = spec_from_file_location('v2_scenario_controller_panel_test', script)
    mod = module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.PanelSequencer()


def test_raise_at_frozen_xy_then_reposition_only_after_fresh_matching_model_state():
    s = sequencer()
    low = (3., .2, .95)
    high = (3., .2, 3.)
    next_anchor = (5., .45, 3.)
    assert s.next_pose(low, next_anchor, 1) == high
    s.acknowledged(True, 2)
    assert s.next_pose(high, next_anchor, 2) is None
    assert s.next_pose(low, next_anchor, 3) is None
    assert s.next_pose(high, next_anchor, 4) == next_anchor


def test_wait_for_xy_observation_then_lower_at_actual_xy():
    s = sequencer()
    first = (1., 0., 3.)
    staged = (3., .1, 3.)
    desired_low = (3.2, .3, .95)
    assert s.next_pose(first, staged, 1) == staged
    s.acknowledged(True, 2)
    assert s.next_pose(first, desired_low, 3) is None
    low = s.next_pose(staged, desired_low, 4)
    assert low == (3., .1, .95)
    s.acknowledged(True, 5)
    assert s.next_pose(low, (9., 1., .95), 6) is None


def test_failed_request_retries_identical_pose_even_if_event_changes():
    s = sequencer()
    low = (2., .3, .95)
    high = (2., .3, 3.)
    assert s.next_pose(low, (4., .1, 3.), 1) == high
    s.acknowledged(False, 2)
    assert s.next_pose(low, (4., .1, .95), 3) == high
