"""Workspace-wide contract verification for topics, services, TF/URDF extrinsics, QoS, and parameters."""
from __future__ import annotations

import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import pytest
import yaml

from go2_tests.contracts import (
    CANONICAL_FRAMES,
    CANONICAL_SERVICES,
    CANONICAL_TOPICS,
    NOMINAL_SENSOR_JOINTS,
    WORKSPACE_PACKAGES,
)


def _load_yaml(pkg: str, *rel_parts: str) -> dict:
    path = os.path.join(get_package_share_directory(pkg), *rel_parts)
    assert os.path.isfile(path), f'Missing YAML config: {path}'
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    assert isinstance(data, dict), f'Expected mapping in {path}'
    return data


def test_workspace_packages_installed_without_shadowing():
    expected_install = os.path.realpath(
        os.environ.get('GO2_TRACKING_INSTALL_BASE', os.path.expanduser('~/go2_tracking_ws_build/install'))
    )
    for pkg in WORKSPACE_PACKAGES:
        share_dir = os.path.realpath(get_package_share_directory(pkg))
        prefix = os.path.realpath(get_package_prefix(pkg))
        assert os.path.isdir(share_dir), f'Missing share directory for {pkg}'
        assert 'go2w_driver_ws' not in share_dir, f'Legacy overlay shadowed {pkg}: {share_dir}'
        if os.path.isdir(expected_install):
            assert prefix.startswith(expected_install) or share_dir.startswith(expected_install), (
                f'Package {pkg} resolved outside {expected_install}: {prefix}'
            )


def test_go2_interfaces_schema_and_constants():
    from go2_interfaces.msg import (
        BehaviorState,
        GestureCommand,
        SafetyStatus,
        SystemMetrics,
        TargetArray,
        TargetState,
    )
    from go2_interfaces.srv import SafetyEstop, SetTargetLock, SetTrackingMode

    assert BehaviorState.STATE_IDLE == 0
    assert BehaviorState.STATE_TRACKING == 1
    assert BehaviorState.STATE_OCCLUDED_PREDICT == 2
    assert BehaviorState.STATE_SEARCHING == 3
    assert BehaviorState.STATE_PAUSED == 4
    assert BehaviorState.STATE_ESTOP == 5
    assert BehaviorState.STATE_FAULT == 6

    assert SafetyStatus.RISK_NORMAL == 0
    assert SafetyStatus.RISK_SLOWDOWN == 1
    assert SafetyStatus.RISK_STOP == 2
    assert SafetyStatus.RISK_ESTOP == 3

    assert TargetState.STATUS_NONE == 0
    assert TargetState.STATUS_TRACKING == 1
    assert TargetState.STATUS_OCCLUDED == 2
    assert TargetState.STATUS_LOST == 3

    assert GestureCommand.GESTURE_NONE == 0
    assert GestureCommand.GESTURE_START_RESUME == 1
    assert GestureCommand.GESTURE_PAUSE == 2
    assert GestureCommand.GESTURE_STOP == 3
    assert GestureCommand.GESTURE_POINT_SELECT == 4

    ts = TargetState()
    for field in (
        'header', 'target_id', 'class_name', 'confidence', 'bbox', 'center_x', 'center_y',
        'distance', 'bearing', 'velocity', 'position_3d', 'distance_valid',
        'tracking_status', 'reid_similarity',
    ):
        assert hasattr(ts, field), f'TargetState missing field {field}'
    assert len(ts.bbox) == 4

    ta = TargetArray()
    assert hasattr(ta, 'header') and hasattr(ta, 'targets')

    sm = SystemMetrics()
    for field in (
        'header', 'visual_fps', 'control_hz', 'pipeline_latency_ms', 'distance_error_m',
        'cmd_vx', 'cmd_vy', 'cmd_wz', 'actual_vx', 'actual_vy', 'actual_wz',
    ):
        assert hasattr(sm, field), f'SystemMetrics missing field {field}'

    lock_req = SetTargetLock.Request()
    lock_res = SetTargetLock.Response()
    assert all(hasattr(lock_req, f) for f in ('lock', 'target_id', 'target_class', 'norm_x', 'norm_y'))
    assert all(hasattr(lock_res, f) for f in ('success', 'locked_target_id', 'message'))

    mode_req = SetTrackingMode.Request()
    mode_res = SetTrackingMode.Response()
    assert hasattr(mode_req, 'command')
    assert all(hasattr(mode_res, f) for f in ('success', 'current_state', 'message'))

    estop_req = SafetyEstop.Request()
    estop_res = SafetyEstop.Response()
    assert all(hasattr(estop_req, f) for f in ('engage', 'reason'))
    assert all(hasattr(estop_res, f) for f in ('success', 'message'))


def test_master_config_and_cross_package_parameters():
    master = _load_yaml('go2_bringup', 'config', 'tracking_system.yaml')
    global_p = master['/**']['ros__parameters']
    assert global_p['frames'] == CANONICAL_FRAMES
    assert global_p['topics'] == CANONICAL_TOPICS
    assert global_p['services'] == CANONICAL_SERVICES
    assert master['go2_sport_driver_node']['ros__parameters']['allow_hardware_tx'] is False

    driver_cfg = _load_yaml('go2_driver', 'config', 'driver_real.yaml')
    sport_p = driver_cfg['go2_sport_driver_node']['ros__parameters']
    sensor_p = driver_cfg['go2_sensor_driver_node']['ros__parameters']
    cam_p = driver_cfg['go2_camera_driver_node']['ros__parameters']
    assert sport_p['allow_hardware_tx'] is False
    assert sport_p['cmd_vel_topic'] == '/cmd_vel'
    assert sport_p['vx_min'] == pytest.approx(-0.20)
    assert sport_p['vx_max'] == pytest.approx(0.30)
    assert sensor_p['lidar_frame'] == 'utlidar_lidar'
    assert sensor_p['imu_frame'] == 'imu_link'
    assert cam_p['camera_frame'] == 'camera_optical_frame'

    ctrl_cfg = _load_yaml('go2_control', 'config', 'control_params.yaml')
    trk_p = ctrl_cfg['tracking_controller_node']['ros__parameters']
    smo_p = ctrl_cfg['velocity_smoother_node']['ros__parameters']
    assert trk_p['d_ref'] == pytest.approx(1.20)
    assert trk_p['output_topic'] == '/tracking/cmd_vel'
    assert smo_p['allow_direct_tracking_bypass'] is False
    assert smo_p['planning_cmd_topic'] == '/planning/cmd_vel'
    assert smo_p['output_topic'] == '/control/cmd_vel'
    assert smo_p['cmd_timeout_sec'] == pytest.approx(0.20)
    assert smo_p['vx_min'] == pytest.approx(-0.25)
    assert smo_p['vx_max'] == pytest.approx(0.42)
    assert smo_p['vy_max'] == pytest.approx(0.20)
    assert smo_p['wz_max'] == pytest.approx(0.75)

    ctrl_real = _load_yaml('go2_control', 'config', 'control_params_real.yaml')
    assert ctrl_real['velocity_smoother_node']['ros__parameters']['vx_max'] == pytest.approx(0.30)
    assert ctrl_real['velocity_smoother_node']['ros__parameters']['vy_max'] == pytest.approx(0.15)
    assert ctrl_real['velocity_smoother_node']['ros__parameters']['wz_max'] == pytest.approx(0.50)

    safety_cfg = _load_yaml('go2_safety', 'config', 'safety_params.yaml')['safety_supervisor_node']['ros__parameters']
    assert safety_cfg['input_cmd_topic'] == '/control/cmd_vel'
    assert safety_cfg['output_cmd_topic'] == '/cmd_vel'
    assert safety_cfg['cmd_timeout_sec'] == pytest.approx(0.20)
    assert safety_cfg['sensor_timeout_sec'] == pytest.approx(0.50)
    assert safety_cfg['require_scan'] is True
    assert safety_cfg['stop_distance_m'] == pytest.approx(0.46)
    assert safety_cfg['stop_release_distance_m'] == pytest.approx(0.56)
    assert safety_cfg['slowdown_distance_m'] == pytest.approx(0.90)
    assert safety_cfg['slowdown_release_distance_m'] == pytest.approx(1.02)
    assert safety_cfg['omni_stop_distance_m'] == pytest.approx(0.28)

    fusion_cfg = _load_yaml('go2_fusion', 'config', 'fusion_params.yaml')
    lidar_p = fusion_cfg['lidar_scan_node']['ros__parameters']
    cam_lidar_p = fusion_cfg['camera_lidar_fusion_node']['ros__parameters']
    assert lidar_p['target_frame'] == 'base_footprint'
    assert lidar_p['body_box_half_x'] == pytest.approx(0.42)
    assert lidar_p['body_box_half_y'] == pytest.approx(0.26)
    assert cam_lidar_p['default_camera_frame'] == 'camera_optical_frame'
    assert cam_lidar_p['default_lidar_frame'] == 'utlidar_lidar'

    nav_cfg = _load_yaml('go2_navigation', 'config', 'local_planner_params.yaml')
    lp_p = nav_cfg['local_planner_node']['ros__parameters']
    assert lp_p['planner_mode'] == 'v2_dwa'
    assert lp_p['tracking_cmd_topic'] == '/tracking/cmd_vel'
    assert lp_p['planning_cmd_topic'] == '/planning/cmd_vel'
    assert lp_p['nav2_cmd_topic'] == '/nav2/cmd_vel'

    mppi_cfg = _load_yaml('go2_navigation', 'config', 'nav2_local_mppi_params.yaml')
    assert mppi_cfg['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] == '/nav2/cmd_vel'
    assert mppi_cfg['local_costmap']['local_costmap']['ros__parameters']['global_frame'] == 'odom'
    assert mppi_cfg['local_costmap']['local_costmap']['ros__parameters']['robot_base_frame'] == 'base_footprint'

    beh_cfg = _load_yaml('go2_behavior', 'config', 'behavior_params.yaml')['behavior_manager_node']['ros__parameters']
    assert beh_cfg['occlusion_enter_sec'] == pytest.approx(0.35)
    assert beh_cfg['occlusion_predict_sec'] == pytest.approx(1.50)
    assert beh_cfg['search_timeout_sec'] == pytest.approx(8.00)

    perc_cfg = _load_yaml('go2_perception', 'config', 'perception_params.yaml')['yolo_bytetrack_node']['ros__parameters']
    assert perc_cfg['image_topic'] == '/camera/image_raw'
    assert perc_cfg['detections_topic'] == '/perception/detections'

    dash_cfg = _load_yaml('go2_dashboard', 'config', 'dashboard_params.yaml')['dashboard_bridge_node']['ros__parameters']
    assert dash_cfg['mock_mode'] is False
    assert dash_cfg['target_ref_distance_m'] == pytest.approx(1.20)

    mot_cfg = _load_yaml('go2_simulation', 'config', 'motion_adapter.yaml')['sim_motion_adapter']['ros__parameters']
    assert mot_cfg['input_topic'] == '/go2/cmd_vel_backend'
    assert mot_cfg['fallback_cmd_topic'] == '/cmd_vel'

    state_cfg = _load_yaml('go2_simulation', 'config', 'state_adapter.yaml')['sim_state_adapter']['ros__parameters']
    assert state_cfg['odom_frame'] == 'odom'
    assert state_cfg['footprint_frame'] == 'base_footprint'
    assert state_cfg['base_frame'] == 'base'


def test_urdf_xacro_and_tf_extrinsics_contract():
    xacro_bin = shutil.which('xacro')
    assert xacro_bin is not None, 'xacro CLI must be installed in ROS 2 environment'

    pkg_desc = get_package_share_directory('go2_description')
    xacro_file = os.path.join(pkg_desc, 'urdf', 'go2_edu.urdf.xacro')
    assert os.path.isfile(xacro_file)

    for sim_mode in ('quadruped', 'kinematic'):
        proc = subprocess.run(
            [xacro_bin, xacro_file, f'sim_mode:={sim_mode}'],
            check=True,
            capture_output=True,
            text=True,
            timeout=15,
        )
        root = ET.fromstring(proc.stdout)
        links = {el.attrib['name'] for el in root.findall('link') if 'name' in el.attrib}
        expected_links = {
            'base', 'imu_link', 'radar', 'utlidar_lidar', 'camera_link', 'camera_optical_frame',
            *(
                f'{leg}_{part}'
                for leg in ('FL', 'FR', 'RL', 'RR')
                for part in ('hip', 'thigh', 'calf', 'foot')
            ),
        }
        missing = expected_links - links
        assert not missing, f'Missing URDF links in sim_mode={sim_mode}: {missing}'

        joints = {el.attrib['name']: el for el in root.findall('joint') if 'name' in el.attrib}
        for jname, expected in NOMINAL_SENSOR_JOINTS.items():
            assert jname in joints, f'Missing sensor joint {jname}'
            jel = joints[jname]
            assert jel.find('parent').attrib['link'] == expected['parent']
            assert jel.find('child').attrib['link'] == expected['child']
            origin = jel.find('origin')
            xyz = [float(v) for v in origin.attrib.get('xyz', '0 0 0').split()]
            rpy = [float(v) for v in origin.attrib.get('rpy', '0 0 0').split()]
            for a, b in zip(xyz, expected['xyz']):
                assert math.isclose(a, b, abs_tol=1e-4), f'{jname} xyz mismatch: {xyz} vs {expected["xyz"]}'
            for a, b in zip(rpy, expected['rpy']):
                assert math.isclose(a, b, abs_tol=1e-4), f'{jname} rpy mismatch: {rpy} vs {expected["rpy"]}'

        # Single odom->base_footprint broadcaster invariant: kinematic planar_move must not publish odom TF
        if sim_mode == 'kinematic':
            planar_plugins = [
                p for p in root.findall('.//plugin')
                if 'planar_move' in p.attrib.get('filename', '')
            ]
            assert planar_plugins, 'kinematic mode must expose gazebo_ros_planar_move plugin'
            for plg in planar_plugins:
                pub_odom_tf = plg.findtext('publish_odom_tf')
                assert pub_odom_tf is not None and pub_odom_tf.strip().lower() == 'false'


@pytest.mark.parametrize(
    'camera_args, expected',
    [
        ([], ('1280', '720', '20')),
        (['camera_profile:=compact'], ('640', '360', '12')),
    ],
)
def test_gazebo_camera_profiles_preserve_geometry(camera_args, expected):
    pkg_desc = get_package_share_directory('go2_description')
    xacro_file = os.path.join(pkg_desc, 'urdf', 'go2_edu.urdf.xacro')
    result = subprocess.run(
        ['xacro', xacro_file, 'sim_mode:=kinematic', *camera_args],
        check=True,
        capture_output=True,
        text=True,
        timeout=15,
    )
    camera = ET.fromstring(result.stdout).find(".//sensor[@name='front_rgb_camera']")
    assert camera is not None
    assert (
        camera.findtext('camera/image/width'),
        camera.findtext('camera/image/height'),
        camera.findtext('update_rate'),
    ) == expected
    assert float(camera.findtext('camera/horizontal_fov')) == pytest.approx(1.919862)


def test_live_ros2_qos_and_single_cmd_vel_authority():
    """Spawn core C++/Python nodes in an isolated ROS_DOMAIN_ID and verify live QoS + topics + services."""
    domain_id = str(120 + (os.getpid() % 90))
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = domain_id
    env['ROS_LOCALHOST_ONLY'] = '1'
    env['PYTHONUNBUFFERED'] = '1'

    probe_script = r"""
import json, os, signal, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy

procs = []
def launch(cmd):
    p = subprocess.Popen(
        cmd,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    procs.append(p)
    return p

try:
    launch(['ros2', 'run', 'go2_safety', 'safety_supervisor_node', '--ros-args', '-p', 'use_sim_time:=false'])
    launch(['ros2', 'run', 'go2_behavior', 'behavior_manager_node', '--ros-args', '-p', 'use_sim_time:=false'])
    launch(['ros2', 'run', 'go2_control', 'tracking_controller_node', '--ros-args', '-p', 'use_sim_time:=false'])
    launch(['ros2', 'run', 'go2_control', 'velocity_smoother_node', '--ros-args', '-p', 'use_sim_time:=false'])
    launch(['ros2', 'run', 'go2_navigation', 'local_planner_node', '--ros-args', '-p', 'use_sim_time:=false'])
    launch(['ros2', 'run', 'go2_fusion', 'lidar_scan_node', '--ros-args', '-p', 'use_sim_time:=false'])
    launch(['ros2', 'run', 'go2_fusion', 'camera_lidar_fusion_node', '--ros-args', '-p', 'use_sim_time:=false'])
    launch(['ros2', 'run', 'go2_perception', 'yolo_bytetrack_node', '--ros-args', '-p', 'use_sim_time:=false', '-p', 'backend:=mock'])
    launch(['ros2', 'run', 'go2_interaction', 'gesture_node', '--ros-args', '-p', 'use_sim_time:=false', '-p', 'detector_backend:=mock'])
    launch(['ros2', 'run', 'go2_driver', 'go2_sport_driver_node', '--ros-args', '-p', 'use_sim_time:=false', '-p', 'allow_hardware_tx:=false', '-p', 'dry_run:=true'])

    rclpy.init()
    probe = Node('qa_contract_probe')

    deadline = time.monotonic() + 12.0
    required_pubs = {
        '/cmd_vel': ('safety_supervisor_node', ReliabilityPolicy.RELIABLE),
        '/control/cmd_vel': ('velocity_smoother_node', ReliabilityPolicy.RELIABLE),
        '/planning/cmd_vel': ('local_planner_node', ReliabilityPolicy.RELIABLE),
        '/tracking/cmd_vel': ('tracking_controller_node', ReliabilityPolicy.RELIABLE),
        '/behavior/state': ('behavior_manager_node', ReliabilityPolicy.RELIABLE),
        '/safety/status': ('safety_supervisor_node', ReliabilityPolicy.RELIABLE),
        '/scan': ('lidar_scan_node', ReliabilityPolicy.RELIABLE),
        '/perception/target': ('camera_lidar_fusion_node', ReliabilityPolicy.RELIABLE),
        '/perception/detections': ('yolo_bytetrack_node', ReliabilityPolicy.RELIABLE),
        '/perception/gesture': ('gesture_node', ReliabilityPolicy.RELIABLE),
    }
    required_subs = {
        '/camera/image_raw': {'yolo_bytetrack_node': ReliabilityPolicy.BEST_EFFORT, 'gesture_node': ReliabilityPolicy.BEST_EFFORT},
        '/camera/camera_info': {'yolo_bytetrack_node': ReliabilityPolicy.BEST_EFFORT, 'camera_lidar_fusion_node': ReliabilityPolicy.BEST_EFFORT, 'behavior_manager_node': ReliabilityPolicy.BEST_EFFORT},
        '/lidar/points': {'lidar_scan_node': ReliabilityPolicy.BEST_EFFORT, 'camera_lidar_fusion_node': ReliabilityPolicy.BEST_EFFORT},
        '/scan': {'safety_supervisor_node': ReliabilityPolicy.BEST_EFFORT, 'local_planner_node': ReliabilityPolicy.BEST_EFFORT},
        '/cmd_vel': {'go2_sport_driver_node': ReliabilityPolicy.RELIABLE},
    }
    required_services = {'/behavior/set_target_lock', '/behavior/set_tracking_mode', '/safety/estop'}

    ok = False
    last_err = ''
    while time.monotonic() < deadline:
        rclpy.spin_once(probe, timeout_sec=0.1)
        try:
            for topic, (exp_node, exp_rel) in required_pubs.items():
                infos = probe.get_publishers_info_by_topic(topic)
                names = [i.node_name for i in infos]
                assert exp_node in names, f'Missing publisher {exp_node} on {topic}: got {names}'
                if topic == '/cmd_vel':
                    assert set(names) == {'safety_supervisor_node'}, f'Forbidden /cmd_vel publisher: {names}'
                for i in infos:
                    if i.node_name == exp_node:
                        assert i.qos_profile.reliability == exp_rel, f'{topic} pub {exp_node} QoS {i.qos_profile.reliability}'

            for topic, exp_map in required_subs.items():
                infos = probe.get_subscriptions_info_by_topic(topic)
                by_name = {i.node_name: i.qos_profile.reliability for i in infos}
                for node_name, exp_rel in exp_map.items():
                    assert node_name in by_name, f'Missing sub {node_name} on {topic}: got {list(by_name)}'
                    assert by_name[node_name] == exp_rel, f'{topic} sub {node_name} QoS {by_name[node_name]}'

            srv_names = {name for name, _types in probe.get_service_names_and_types()}
            missing_srvs = required_services - srv_names
            assert not missing_srvs, f'Missing services: {missing_srvs}'
            ok = True
            break
        except AssertionError as exc:
            last_err = str(exc)
            time.sleep(0.2)

    probe.destroy_node()
    rclpy.shutdown()
    if not ok:
        print(json.dumps({'ok': False, 'error': last_err}))
        sys.exit(1)
    print(json.dumps({'ok': True}))
finally:
    for p in procs:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGTERM)
        except Exception:
            pass
    time.sleep(0.3)
    for p in procs:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
        except Exception:
            pass
"""
    with tempfile.NamedTemporaryFile('w', suffix='.py', delete=False) as tf:
        tf.write(probe_script)
        probe_path = tf.name

    try:
        res = subprocess.run(
            [sys.executable, probe_path],
            env=env,
            capture_output=True,
            text=True,
            timeout=25,
        )
        assert res.returncode == 0, (
            f'Live ROS 2 QoS/topic contract failed (rc={res.returncode}):\n'
            f'stdout={res.stdout}\nstderr={res.stderr}'
        )
        payload = json.loads(res.stdout.strip().splitlines()[-1])
        assert payload.get('ok') is True
    finally:
        if os.path.exists(probe_path):
            os.remove(probe_path)
