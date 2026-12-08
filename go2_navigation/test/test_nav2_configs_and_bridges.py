import importlib.util
import math
import os
import xml.etree.ElementTree as ET

import yaml


PKG_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
EXPECTED_FOOTPRINT = '[[0.36, 0.20], [0.36, -0.20], [-0.36, -0.20], [-0.36, 0.20]]'


def _load_yaml(rel_path):
    with open(os.path.join(PKG_DIR, rel_path), 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def _load_module(rel_path, mod_name):
    full_path = os.path.join(PKG_DIR, rel_path)
    spec = importlib.util.spec_from_file_location(mod_name, full_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_local_planner_yaml_defaults():
    cfg = _load_yaml('config/local_planner_params.yaml')['local_planner_node']['ros__parameters']
    assert cfg['planner_mode'] == 'v2_dwa'
    assert cfg['tracking_cmd_topic'] == '/tracking/cmd_vel'
    assert cfg['planning_cmd_topic'] == '/planning/cmd_vel'
    assert cfg['scan_topic'] == '/scan'
    assert cfg['vx_min'] == -0.25
    assert cfg['vx_max'] == 0.42
    assert cfg['vy_max'] == 0.20
    assert cfg['wz_max'] == 0.75


def test_nav2_mppi_params_and_safety_authority():
    cfg = _load_yaml('config/nav2_local_mppi_params.yaml')
    ctrl = cfg['controller_server']['ros__parameters']
    assert ctrl['controller_frequency'] == 12.5
    fp = ctrl['FollowPath']
    assert fp['plugin'] == 'nav2_mppi_controller::MPPIController'
    assert fp['motion_model'] == 'Omni'
    assert fp['vx_max'] == 0.42
    assert fp['vx_min'] == -0.25
    assert fp['vy_max'] == 0.20
    assert fp['wz_max'] == 0.75
    assert fp['model_dt'] >= (1.0 / ctrl['controller_frequency']) - 1e-9

    for scope in ('local_costmap', 'global_costmap'):
        p = cfg[scope][scope]['ros__parameters']
        assert p['global_frame'] == 'odom'
        assert p['robot_base_frame'] == 'base_footprint'
        assert p['footprint'] == EXPECTED_FOOTPRINT
        assert p['obstacle_layer']['scan']['topic'] == '/scan'

    local_pred = cfg['local_costmap']['local_costmap']['ros__parameters']['predicted_obstacle_layer']
    assert local_pred['predicted_cloud']['topic'] == '/navigation/predicted_obstacle_cloud'
    assert local_pred['predicted_cloud']['clearing'] is True

    # Nav2 must NEVER publish directly to /cmd_vel (strict single-output authority in go2_safety)
    cm = cfg['collision_monitor']['ros__parameters']
    assert cm['cmd_vel_out_topic'] == '/nav2/cmd_vel'
    assert cm['cmd_vel_out_topic'] != '/cmd_vel'

    bt_p = cfg['bt_navigator']['ros__parameters']
    assert 'default_nav_to_pose_bt_xml' in bt_p
    assert 'default_nav_through_poses_bt_xml' in bt_p
    assert 'nav2_compute_path_through_poses_action_bt_node' in bt_p['plugin_lib_names']
    assert 'nav2_remove_passed_goals_action_bt_node' in bt_p['plugin_lib_names']
    assert 'bt_navigator_navigate_to_pose_rclcpp_node' in cfg
    assert 'bt_navigator_navigate_through_poses_rclcpp_node' in cfg


def test_follow_target_bt_xml_valid():
    bt = ET.parse(os.path.join(PKG_DIR, 'behavior_trees', 'follow_target_bt.xml')).getroot()
    assert bt.find('.//RateController') is not None
    assert bt.find('.//ComputePathToPose') is not None
    assert bt.find('.//FollowPath') is not None

    bt2 = ET.parse(os.path.join(PKG_DIR, 'behavior_trees', 'follow_target_through_poses_bt.xml')).getroot()
    assert bt2.find('.//RateController') is not None
    assert bt2.find('.//RemovePassedGoals') is not None
    assert bt2.find('.//ComputePathThroughPoses') is not None
    assert bt2.find('.//FollowPath') is not None


def test_dynamic_obstacle_costmap_bridge_prediction():
    mod = _load_module('scripts/dynamic_obstacle_costmap_bridge.py', 'dynamic_obstacle_costmap_bridge')
    pts = mod.generate_predicted_points(
        obstacles=[
            {'id': 1, 'x': 2.0, 'y': 0.0, 'vx': 0.0, 'vy': -0.5, 'speed': 0.5, 'radius': 0.25, 'is_moving': True},
            {'id': 2, 'x': 1.0, 'y': 1.0, 'vx': 0.0, 'vy': 0.0, 'speed': 0.0, 'radius': 0.25, 'is_moving': False},
        ],
        robot_pose_xyyaw=(0.0, 0.0, 0.0),
        obs_frame='odom',
    )
    clearing_pts = [(x, y, z) for x, y, z in pts if math.hypot(x, y) > 3.5]
    marked_pts = [(x, y, z) for x, y, z in pts if math.hypot(x, y) <= 3.5]
    assert len(clearing_pts) == 180
    assert len(marked_pts) > 0
    assert all(math.hypot(x, y) >= 0.65 for x, y, _ in marked_pts)


def test_nav2_goal_bridge_standoff_geometry():
    mod = _load_module('scripts/nav2_goal_bridge.py', 'nav2_goal_bridge')
    # Robot at (1.0, 2.0, yaw=pi/2), target 3.0 m straight ahead in base_footprint -> (1.0, 5.0) in odom
    goal = mod.compute_standoff_goal_odom(
        robot_pose_xyyaw=(1.0, 2.0, math.pi / 2.0),
        target_rel_xy=(3.0, 0.0),
        standoff_distance_m=1.20,
    )
    assert goal is not None
    gx, gy, gyaw = goal
    assert math.isclose(gx, 1.0, abs_tol=1e-5)
    assert math.isclose(gy, 3.8, abs_tol=1e-5)
    assert math.isclose(gyaw, math.pi / 2.0, abs_tol=1e-5)

    # Gate small shifts, accept larger target moves
    assert mod.should_send_goal_update((1.05, 3.85, math.pi / 2.0), goal, min_shift_m=0.25) is False
    assert mod.should_send_goal_update((1.40, 3.80, math.pi / 2.0), goal, min_shift_m=0.25) is True

    # Non-finite coordinates return None safely
    assert mod.compute_standoff_goal_odom((0.0, 0.0, 0.0), (math.nan, 1.0)) is None
