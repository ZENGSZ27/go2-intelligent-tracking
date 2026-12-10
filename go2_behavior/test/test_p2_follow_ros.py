"""ROS integration: actual installed console entry point, isolated domain supplied by caller."""
import json
import os
import shutil
import signal
import subprocess
import time

import pytest


@pytest.mark.skipif(os.environ.get('P2_RUN_ROS_TEST') != '1', reason='opt-in isolated ROS domain')
def test_ros_entry_disarmed_capture_stop_and_rearm_timeout():
    rclpy = pytest.importorskip('rclpy')
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import Twist
    from go2_interfaces.msg import SafetyStatus, TargetState
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    assert shutil.which('ros2') and os.environ.get('ROS_DOMAIN_ID')
    # Isolate all endpoints, even on a prepared localhost domain shared with a simulation.
    maps = []
    for topic in ('/clock', '/scan', '/odom', '/safety/status', '/p2/target',
                  '/p2/state', '/control/cmd_vel', '/p2/enable'):
        maps.extend(['-r', f'{topic}:=/p2_test_{os.getpid()}{topic}'])
    rclpy.init(args=['--ros-args', *maps])
    n = rclpy.create_node('p2_fixture')
    clock = n.create_publisher(Clock, '/clock', 10)
    targets = n.create_publisher(TargetState, '/p2/target', 10)
    safety = n.create_publisher(SafetyStatus, '/safety/status', 10)
    scan = n.create_publisher(LaserScan, '/scan', 10)
    odo = n.create_publisher(Odometry, '/odom', 10)
    states, cmds = [], []
    n.create_subscription(String, '/p2/state', lambda m: states.append(json.loads(m.data)), 10)
    n.create_subscription(Twist, '/control/cmd_vel', lambda m: cmds.append((m.linear.x, m.angular.z)), 10)
    client = n.create_client(SetBool, '/p2/enable')
    proc = subprocess.Popen(['ros2', 'run', 'go2_behavior', 'p2_follow_node', '--ros-args',
                             '-p', 'use_sim_time:=true', '-p', 'search_timeout_sec:=1.0', *maps],
                            start_new_session=True)
    origin = time.monotonic()
    def pump(duration, ident=8):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            sim = int((10. + time.monotonic() - origin) * 1e9)
            c = Clock()
            c.clock.sec, c.clock.nanosec = divmod(sim, 10**9)
            clock.publish(c)
            # Simulated camera/scan samples are slightly older than the /clock update.
            stamp_sec, stamp_ns = divmod(sim - 80_000_000, 10**9)
            sample = Time(sec=stamp_sec, nanosec=stamp_ns)
            ss = SafetyStatus()
            ss.header.stamp = sample
            ss.safe_to_move, ss.active_reason = True, 'OK'
            safety.publish(ss)
            s = LaserScan()
            s.header.stamp = sample
            s.range_min, s.range_max, s.angle_increment = .1, 6., 6.283185307179586/360.
            s.ranges = [3.] * 360
            scan.publish(s)
            o = Odometry()
            o.header.stamp = sample
            odo.publish(o)
            t = TargetState()
            t.header.stamp = sample
            t.distance_valid = ident > 0
            t.tracking_status = t.STATUS_TRACKING if ident > 0 else t.STATUS_LOST
            t.target_id, t.distance, t.bearing = ident, 2., .2
            targets.publish(t)
            end = time.monotonic() + .04
            while time.monotonic() < end:
                rclpy.spin_once(n, timeout_sec=.003)
            assert proc.poll() is None
    try:
        assert client.wait_for_service(timeout_sec=12.)
        limit = time.monotonic() + 7.
        while (not states or not cmds) and time.monotonic() < limit:
            pump(.15)
        assert states[-1]['state'] == 'STOPPED' and cmds and all(x == (0., 0.) for x in cmds)
        req = SetBool.Request()
        req.data = True
        fut = client.call_async(req)
        pump(.6)
        assert fut.done() and fut.result().success
        assert states[-1]['state'] == 'FOLLOW' and any(v > 0. for v, _ in cmds), json.dumps(states[-1], sort_keys=True)
        cmds.clear()
        pump(.48, 9)
        assert any(s['state'] == 'LOST' for s in states)
        assert states[-1]['state'] == 'SEARCH' and cmds[-1][0] == 0. and cmds[-1][1] != 0.
        pump(.7, 9)
        assert states[-1]['reason'] == 'search_timeout' and cmds[-1] == (0., 0.)
        pump(.18, 8)
        assert cmds[-1] == (0., 0.) and states[-1]['state'] == 'STOPPED'
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=5)
        n.destroy_node()
        rclpy.shutdown()
