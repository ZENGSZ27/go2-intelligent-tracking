"""Unit and ROS 2 tests for go2_sensor_driver_node and sensor_transforms."""
import math
from types import SimpleNamespace

from builtin_interfaces.msg import Time
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import PointCloud2

from go2_driver.sensor_transforms import (
    SportOdomEstimator,
    apply_rx_pi_transform,
    build_imu_msg,
    build_joint_state_msg,
    build_pointcloud2,
    euler_to_quat,
    extract_pointcloud2_xyz_intensity,
    rpy_to_rotation_matrix,
    transform_raw_lidar_points,
    unitree_quat_to_ros,
)


def test_rx_pi_transform_inverts_y_and_z():
    pts = np.array([[1.2, 0.5, -0.8], [0.0, -0.4, 1.1]], dtype=np.float32)
    rect = apply_rx_pi_transform(pts)
    expected = np.array([[1.2, -0.5, 0.8], [0.0, 0.4, -1.1]], dtype=np.float32)
    np.testing.assert_allclose(rect, expected, atol=1e-6)

    # Also verify calibrated mount_rpy roundtrip consistency with URDF utlidar_lidar rotation
    calib_rpy = [-2.925655815, -0.116106845, -0.986111027]
    urdf_rpy = [0.0, 0.263393, math.pi]
    rect_cal = transform_raw_lidar_points(
        pts, apply_rx_pi=True, use_calibrated_mount_rpy=True,
        mount_rpy=calib_rpy, urdf_utlidar_rpy=urdf_rpy,
    )
    r_calib = rpy_to_rotation_matrix(*calib_rpy)
    r_urdf = rpy_to_rotation_matrix(*urdf_rpy)
    np.testing.assert_allclose(rect_cal @ r_urdf.T, pts @ r_calib.T, atol=1e-5)


def test_pointcloud2_extract_filter_and_roundtrip():
    stamp = Time(sec=10, nanosec=500)
    raw_pts = np.array(
        [
            [2.0, 0.5, -0.3],      # valid
            [0.05, 0.0, 0.0],      # too close (<0.15)
            [25.0, 0.0, 0.0],      # too far (>15.0)
            [float('nan'), 1.0, 0.0],
        ],
        dtype=np.float32,
    )
    intens = np.array([10.0, 5.0, 8.0, 2.0], dtype=np.float32)
    msg = build_pointcloud2(raw_pts, stamp=stamp, frame_id='utlidar_lidar', intensities=intens)

    xyz, out_i = extract_pointcloud2_xyz_intensity(msg, range_min=0.15, range_max=15.0)
    assert xyz.shape == (1, 3)
    np.testing.assert_allclose(xyz[0], [2.0, 0.5, -0.3], atol=1e-6)
    assert out_i is not None and out_i[0] == pytest.approx(10.0)


def test_imu_and_joint_state_conversion():
    # Unitree quaternion order is [w, x, y, z] -> ROS (x, y, z, w)
    qx, qy, qz, qw = unitree_quat_to_ros([0.9238795, 0.0, 0.0, 0.3826834])
    assert (qx, qy, qz, qw) == pytest.approx((0.0, 0.0, 0.3826834, 0.9238795), abs=1e-5)

    # Zero quaternion falls back cleanly to RPY
    fx, fy, fz, fw = unitree_quat_to_ros([0.0, 0.0, 0.0, 0.0], [0.0, 0.0, math.pi * 0.5])
    ex, ey, ez, ew = euler_to_quat(0.0, 0.0, math.pi * 0.5)
    assert (fx, fy, fz, fw) == pytest.approx((ex, ey, ez, ew), abs=1e-6)

    motors = [SimpleNamespace(q=float(i) * 0.1, dq=0.05, tau_est=0.2) for i in range(20)]
    lowstate = SimpleNamespace(
        imu_state=SimpleNamespace(
            quaternion=[1.0, 0.0, 0.0, 0.0],
            rpy=[0.02, -0.01, 0.5],
            gyroscope=[0.0, 0.0, 0.25],
            accelerometer=[0.1, -0.1, 9.81],
        ),
        motor_state=motors,
    )
    stamp = Time(sec=5, nanosec=0)
    imu = build_imu_msg(lowstate, stamp=stamp, frame_id='imu_link')
    assert imu.header.frame_id == 'imu_link'
    assert imu.orientation.w == pytest.approx(1.0)
    assert imu.angular_velocity.z == pytest.approx(0.25)
    assert imu.linear_acceleration.z == pytest.approx(9.81)

    js = build_joint_state_msg(lowstate, stamp=stamp)
    assert len(js.name) == 12
    assert js.name[0] == 'FL_hip_joint'
    assert js.position[0] == pytest.approx(0.3)  # FL hip = motor_state[3]
    assert js.name[3] == 'FR_hip_joint'
    assert js.position[3] == pytest.approx(0.0)  # FR hip = motor_state[0]


def test_sport_odom_estimator_planar_and_body_tf():
    est = SportOdomEstimator(default_body_height_m=0.30)
    sp1 = SimpleNamespace(
        position=[10.0, 5.0, 0.29],
        velocity=[0.2, 0.0, 0.0],
        yaw_speed=0.1,
        imu_state=SimpleNamespace(rpy=[0.02, -0.03, 0.0]),
    )
    sp2 = SimpleNamespace(
        position=[10.1, 5.0, 0.29],
        velocity=[0.2, 0.0, 0.0],
        yaw_speed=0.1,
        imu_state=SimpleNamespace(rpy=[0.02, -0.03, 0.0]),
    )
    est.update_sportmode(sp1, now_sec=1.0)
    est.update_sportmode(sp2, now_sec=1.5)

    stamp = Time(sec=1, nanosec=500000000)
    odom, tf_odom, tf_base = est.build_odom_and_tfs(stamp=stamp, now_sec=1.55)
    assert odom.header.frame_id == 'odom'
    assert odom.child_frame_id == 'base_footprint'
    assert odom.pose.pose.position.x > 0.10
    assert tf_odom.header.frame_id == 'odom'
    assert tf_odom.child_frame_id == 'base_footprint'
    assert tf_odom.transform.translation.z == 0.0
    assert tf_base.header.frame_id == 'base_footprint'
    assert tf_base.child_frame_id == 'base'
    assert tf_base.transform.translation.z == pytest.approx(0.29)


def test_sensor_driver_stops_publishing_stale_odometry_and_recovers(monkeypatch):
    from unittest.mock import Mock
    from unitree_go.msg import SportModeState
    from go2_driver.go2_sensor_driver_node import Go2SensorDriverNode
    import go2_driver.go2_sensor_driver_node as driver_module

    clock = [100.0]
    monkeypatch.setattr(driver_module.time, 'monotonic', lambda: clock[0])
    rclpy.init()
    driver = Go2SensorDriverNode()
    try:
        driver.odom_pub = Mock()
        driver.tf_broadcaster = Mock()
        driver._odom_timer_cb()
        driver.odom_pub.publish.assert_not_called()
        driver.tf_broadcaster.sendTransform.assert_not_called()

        state = SportModeState()
        state.position = [0.0, 0.0, 0.3]
        state.velocity = [0.1, 0.0, 0.0]
        driver._sport_primary_cb(state)
        driver._odom_timer_cb()
        assert driver.odom_pub.publish.call_count == 1
        clock[0] += 1.0
        driver._odom_timer_cb()
        assert driver.odom_pub.publish.call_count == 1
        assert driver.tf_broadcaster.sendTransform.call_count == 1

        # Malformed raw feedback cannot revive a stale stream.
        state.position = [math.nan, 0.0, 0.3]
        driver._sport_primary_cb(state)
        driver._odom_timer_cb()
        assert driver.odom_pub.publish.call_count == 1

        state.position = [0.2, 0.0, 0.3]
        driver._sport_primary_cb(state)
        driver._odom_timer_cb()
        assert driver.odom_pub.publish.call_count == 2
    finally:
        driver.destroy_node()
        rclpy.shutdown()


def test_sensor_driver_ros2_node_roundtrip():
    unitree_go = pytest.importorskip('unitree_go.msg')
    from go2_driver.go2_sensor_driver_node import Go2SensorDriverNode
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, JointState
    import threading
    import time

    rclpy.init()
    try:
        driver = Go2SensorDriverNode()
        helper = Node('test_sensor_helper')
        pub_cloud = helper.create_publisher(PointCloud2, '/utlidar/cloud', qos_profile_sensor_data)
        pub_low = helper.create_publisher(unitree_go.LowState, '/lowstate', qos_profile_sensor_data)
        pub_sport = helper.create_publisher(
            unitree_go.SportModeState, '/lf/sportmodestate', qos_profile_sensor_data
        )

        rx_clouds = []
        rx_imus = []
        rx_joints = []
        rx_odoms = []
        helper.create_subscription(
            PointCloud2, '/lidar/points', lambda m: rx_clouds.append(m), qos_profile_sensor_data
        )
        helper.create_subscription(
            Imu, '/imu/data', lambda m: rx_imus.append(m), qos_profile_sensor_data
        )
        helper.create_subscription(
            JointState, '/joint_states', lambda m: rx_joints.append(m), 10
        )
        helper.create_subscription(Odometry, '/odom', lambda m: rx_odoms.append(m), 10)

        ex = SingleThreadedExecutor()
        ex.add_node(driver)
        ex.add_node(helper)
        stop_ev = threading.Event()
        spin_t = threading.Thread(
            target=lambda: [ex.spin_once(timeout_sec=0.01) for _ in iter(lambda: not stop_ev.is_set(), False)],
            daemon=True,
        )
        spin_t.start()
        try:
            time.sleep(0.05)
            stamp = helper.get_clock().now().to_msg()
            cloud_in = build_pointcloud2(
                np.array([[1.0, 0.5, -0.3]], dtype=np.float32),
                stamp=stamp,
                frame_id='radar',
            )
            pub_cloud.publish(cloud_in)

            low = unitree_go.LowState()
            low.imu_state.quaternion = [1.0, 0.0, 0.0, 0.0]
            low.imu_state.rpy = [0.0, 0.0, 0.0]
            low.bms_state.soc = 88
            pub_low.publish(low)

            sp = unitree_go.SportModeState()
            sp.position = [1.0, 2.0, 0.30]
            pub_sport.publish(sp)

            time.sleep(0.15)
        finally:
            stop_ev.set()
            spin_t.join(timeout=1.0)
            ex.remove_node(helper)
            ex.remove_node(driver)
            helper.destroy_node()
            driver.destroy_node()

        assert len(rx_clouds) >= 1
        assert rx_clouds[0].header.frame_id == 'utlidar_lidar'
        pts_out, _ = extract_pointcloud2_xyz_intensity(rx_clouds[0])
        np.testing.assert_allclose(pts_out[0], [1.0, -0.5, 0.3], atol=1e-5)

        assert len(rx_imus) >= 1
        assert rx_imus[0].header.frame_id == 'imu_link'
        assert len(rx_joints) >= 1
        assert len(rx_joints[0].name) == 12
        assert len(rx_odoms) >= 1
        assert rx_odoms[0].header.frame_id == 'odom'
        assert rx_odoms[0].child_frame_id == 'base_footprint'
    finally:
        if rclpy.ok():
            rclpy.shutdown()
