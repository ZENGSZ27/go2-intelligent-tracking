"""ROS 2 glue for the independent simulation-only P2 controller."""
from dataclasses import asdict, fields
import json
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from go2_interfaces.msg import SafetyStatus, TargetState

from .p2_follow import Config, Follower, ScanEvidence, scan_clearance


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1.e-9


class FollowNode(Node):
    def __init__(self):
        super().__init__('p2_follow_node')
        def param(name, default):
            return self.declare_parameter(name, default).value
        cfg = Config(**{f.name: param(f.name, f.default) for f in fields(Config)})
        self.f = Follower(cfg)
        self.scan_diag = ScanEvidence()
        self.cmd = self.create_publisher(Twist, param('command_topic', '/control/cmd_vel'), 5)
        self.state = self.create_publisher(String, param('state_topic', '/p2/state'), 10)
        self.create_subscription(TargetState, param('target_topic', '/p2/target'), self.vision,
                                 qos_profile_sensor_data)
        self.create_subscription(SafetyStatus, param('safety_topic', '/safety/status'), self.safety, 10)
        self.create_subscription(LaserScan, param('scan_topic', '/scan'), self.scan, 5)
        self.create_subscription(Odometry, param('odom_topic', '/odom'), self.odom, qos_profile_sensor_data)
        self.create_service(SetBool, '/p2/enable', self.enable)
        if param('auto_start', False) and self.simulation():
            self.f.arm(time.monotonic())
        self.last_state = None
        self.last_state_t = 0.
        self.create_timer(.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def simulation(self):
        return bool(self.get_parameter('use_sim_time').value)

    def times(self):
        return self.get_clock().now().nanoseconds * 1.e-9, time.monotonic()

    def enable(self, req, res):
        if req.data and not self.simulation():
            res.success, res.message = False, 'simulation time required'
            return res
        if req.data:
            self.f.arm(time.monotonic())
        else:
            self.f.disable('operator_stop')
        self.tick()
        res.success = True
        res.message = 'arm requested; motion requires valid inputs' if req.data else 'stopped'
        return res

    def vision(self, msg):
        ros, now = self.times()
        fresh = self.f.vision(stamp(msg), ros, now, msg.target_id, msg.distance, msg.bearing,
                              msg.tracking_status == TargetState.STATUS_TRACKING and msg.distance_valid,
                              msg.velocity.x, msg.velocity.y)
        # Issue a zero in this callback rather than waiting a full timer period on loss/near target.
        if fresh and self.f.enabled and (self.f.obs is None or msg.distance <= self.f.cfg.min_distance_m):
            self.tick()

    def safety(self, msg):
        ros, now = self.times()
        self.f.safety(stamp(msg), ros, now, msg.estop_generation, msg.estop_active,
                      msg.safe_to_move, msg.risk_level, msg.cmd_timeout, msg.sensor_timeout,
                      msg.active_reason)
        if msg.estop_active or not self.f.safety_ok:
            self.tick()

    def odom(self, msg):
        ros, now = self.times()
        self.f.odom(stamp(msg), ros, now, msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def scan(self, msg):
        ros, now = self.times()
        clearance = scan_clearance(msg.ranges, msg.range_min, msg.range_max, msg.angle_increment)
        self.scan_diag.observe(self.f, stamp(msg), ros, now, clearance)
        if self.f.running and clearance < .55:
            self.f.disable('obstacle_or_invalid_scan')
        if clearance < .55:
            self.tick()

    def tick(self):
        ros, now = self.times()
        if not self.simulation():
            self.f.disable('simulation_clock_required')
        self.scan_diag.flush(self.f, ros, now)
        out = self.f.step(now, ros)
        m = Twist()
        m.linear.x, m.angular.z = out.linear_mps, out.angular_rps
        self.cmd.publish(m)
        status = (out.state, out.reason, out.target_id)
        if status != self.last_state or now - self.last_state_t >= .1:
            data = asdict(out)
            data['scan_diag'] = self.scan_diag.report(self.f, ros, now)
            self.state.publish(String(data=json.dumps(data, separators=(',', ':'), allow_nan=False)))
            self.last_state, self.last_state_t = status, now


def main(args=None):
    rclpy.init(args=args)
    node = FollowNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.f.disable('shutdown')
            node.tick()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
