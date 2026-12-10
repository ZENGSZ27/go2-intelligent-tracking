#!/usr/bin/env python3
"""Move only the simulated V1 person or optional exhibit, never the robot."""
import json
import math

from gazebo_msgs.srv import SetEntityState
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from go2_simulation.p2_fixture import fixture_frame


class FixtureDriver(Node):
    def __init__(self):
        super().__init__('p2_fixture_driver')
        self.kind = self.declare_parameter('target_kind', 'person').value
        self.entity = 'target_person' if self.kind == 'person' else 'p2_board'
        self.scenario = self.declare_parameter('scenario', 'straight').value
        self.speed = self.declare_parameter('speed_mps', 0.15).value
        fixture_frame(self.kind, self.scenario, 0.0, self.speed)  # reject invalid launch parameters
        self.static_x = self.declare_parameter('static_x_m', 2.2 if self.kind == 'person' else 2.6).value
        if not math.isfinite(self.static_x) or not 1.0 <= self.static_x <= (10.5 if self.kind == 'person' else 20.0):
            raise ValueError('static_x_m must be within the fixture room')
        self.setter = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.t0 = None
        self.pending = None
        self.ok = False
        self.start_service = self.create_service(Trigger, '/p2/fixture/start', self.start_run)
        self.pub = self.create_publisher(String, '/p2/fixture/phase', 10)
        self.timer = self.create_timer(0.05, self.tick)

    def start_run(self, _req, res):
        now = self.get_clock().now().nanoseconds
        if self.t0 is not None:
            res.success, res.message = False, 'Already started; relaunch to reset the entire scene.'
        elif not self.ok or now <= 0:
            res.success, res.message = False, 'Waiting for first successful target placement in Gazebo.'
        else:
            self.t0 = now
            res.success, res.message = True, 'Started ' + self.scenario
        return res

    def tick(self):
        if self.pending is not None and self.pending.done():
            try:
                self.ok = bool(self.pending.result().success)
            except Exception as exc:
                self.get_logger().warn('Gazebo placement failed: ' + str(exc))
                self.ok = False
            self.pending = None
        now = self.get_clock().now().nanoseconds
        elapsed = max(0, now - self.t0) * 1e-9 if self.t0 is not None else 0.0
        frame = fixture_frame(self.kind, self.scenario, elapsed, self.speed)
        phase = frame.phase if self.t0 is not None else 'ready'
        label = dict(target_kind=self.kind, entity=self.entity, scenario=self.scenario, elapsed_s=elapsed, phase=phase,
                     running=self.t0 is not None, placement_ack=self.ok, stamp_ns=now)
        self.pub.publish(String(data=json.dumps(label, separators=(',', ':'))))
        if now <= 0 or self.pending is not None or not self.setter.service_is_ready():
            return
        req = SetEntityState.Request()
        req.state.name = self.entity
        req.state.reference_frame = 'world'
        req.state.pose.position.x = self.static_x if self.scenario == 'static' else frame.x
        req.state.pose.position.y = frame.y
        req.state.pose.position.z = frame.z
        req.state.pose.orientation.z = math.sin(0.5 * frame.yaw)
        req.state.pose.orientation.w = math.cos(0.5 * frame.yaw)
        self.pending = self.setter.call_async(req)


def main(args=None):
    rclpy.init(args=args)
    node = FixtureDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
