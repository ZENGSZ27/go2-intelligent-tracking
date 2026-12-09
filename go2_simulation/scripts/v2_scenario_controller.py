#!/usr/bin/env python3
"""Move real Gazebo actors, publish actual GT and event markers; never command the robot."""
import json
import math

from gazebo_msgs.msg import EntityState, ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PoseStamped
from go2_interfaces.msg import BehaviorState, TargetArray
from go2_interfaces.srv import SetTargetLock
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from go2_simulation.v2_scenarios import Anchor, SCENARIOS, scene_at


class PanelSequencer:
    """Move vertically at observed XY; permit planar travel only when parked high."""

    def __init__(self):
        self.sent = None
        self.ack_generation = None

    def acknowledged(self, success, generation):
        if success:
            self.ack_generation = generation
        else:
            # Retry the exact request, never a different-axis move on error.
            self.ack_generation = None

    def next_pose(self, actual, desired, generation):
        if self.sent is not None:
            if self.ack_generation is None:
                return self.sent
            if generation <= self.ack_generation or math.dist(actual, self.sent) > 1e-3:
                return None
        x, y, z = actual
        dx, dy, dz = desired
        # scene_at uses z=3 for a parked panel and z=.95 when lowered.
        # On the first active tick, descend from the *observed* high position,
        # not the next tracked anchor. Likewise, lift before moving across.
        if dz < 3. or abs(z-3.) > 1e-3:
            dx, dy = x, y
        pose = (dx, dy, dz)
        if math.dist(actual, pose) <= 1e-6:
            return None
        self.sent, self.ack_generation = pose, None
        return pose


class V2ScenarioController(Node):
    def __init__(self):
        super().__init__('v2_scenario_controller')
        self.declare_parameter('scenario', 'crossing_open')
        self.declare_parameter('auto_start', False)
        self.scenario = self.get_parameter('scenario').value
        if self.scenario not in SCENARIOS:
            raise ValueError('Unknown V2 scene')
        self.auto_start = self.get_parameter('auto_start').value
        self.models, self.pending = {}, {}
        self.start_sec = None
        self.anchor = Anchor(3., 0.)
        self.anchor_epoch = -1
        self.panel_was_active = False
        self.panel_sequence = PanelSequencer()
        self.model_generation = 0
        self.errors = 0
        self.latest_behavior = None
        self.detections = None
        self.lock_future = None
        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.lock_cli = self.create_client(SetTargetLock, '/behavior/set_target_lock')
        self.status_pub = self.create_publisher(String, '/v2_demo/status', 10)
        self.gt_pub = self.create_publisher(PoseStamped, '/sim/target_gt', 10)
        self.create_subscription(ModelStates, '/gazebo/model_states', self._states, 10)
        self.create_subscription(BehaviorState, '/behavior/state', self._behavior, 10)
        self.create_subscription(TargetArray, '/perception/detections', self._detections, 5)
        self.create_service(Trigger, '/v2_demo/start', self._start)
        self.create_timer(.05, self._tick)

    def _states(self, msg):
        self.models = dict(zip(msg.name, msg.pose))
        self.model_generation += 1
        target = self.models.get('target_person')
        if target is not None:
            gt = PoseStamped()
            gt.header.stamp = self.get_clock().now().to_msg()
            gt.header.frame_id = 'world'
            gt.pose = target  # Observed, never the requested service position.
            self.gt_pub.publish(gt)

    def _behavior(self, msg):
        self.latest_behavior = msg

    def _detections(self, msg):
        self.detections = msg

    def _ready(self):
        return all(n in self.models for n in ('go2_edu', 'target_person', 'distractor_person', 'gate', 'occlusion_panel'))

    def _start(self, request, response):
        if not self._ready() or self.latest_behavior is None or self.latest_behavior.state != BehaviorState.STATE_TRACKING:
            response.success, response.message = False, 'Wait for actual entities and manually lock the original first'
        elif self.start_sec is not None:
            response.success, response.message = False, 'Scene already started; restart launch for another round'
        else:
            self.start_sec = self.get_clock().now().nanoseconds * 1e-9
            response.success, response.message = True, 'Started once; no further automatic relocking'
        return response

    def _auto_lock(self):
        if self.lock_future is not None or not self.lock_cli.service_is_ready() or not self.detections:
            return
        if self.latest_behavior and self.latest_behavior.state == BehaviorState.STATE_TRACKING:
            self.start_sec = self.get_clock().now().nanoseconds * 1e-9
            return
        robot, target = self.models['go2_edu'], self.models['target_person']
        q = robot.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        bearing = math.atan2(target.position.y-robot.position.y, target.position.x-robot.position.x)-yaw
        candidates = [d for d in self.detections.targets if d.class_name == 'person' and d.target_id > 0]
        if candidates:
            original = min(candidates, key=lambda d: abs(math.atan2(math.sin(d.bearing-bearing), math.cos(d.bearing-bearing))))
            req = SetTargetLock.Request(lock=True, target_id=int(original.target_id), target_class='person', norm_x=-1., norm_y=-1.)
            self.lock_future = self.lock_cli.call_async(req)

    def _tick(self):
        if not self.cli.service_is_ready() or not self._ready():
            return
        if self.auto_start and self.start_sec is None:
            self._auto_lock()
            if self.lock_future is not None and self.lock_future.done():
                self.lock_future = None
        t = 0. if self.start_sec is None else max(0., self.get_clock().now().nanoseconds*1e-9-self.start_sec)
        robot = self.models['go2_edu'].position
        # Freeze event locations from actual poses, not the target trajectory.
        if self.scenario == 'crossing_open':
            if self.anchor_epoch < 0:
                self.anchor = Anchor(3., 0.)
                self.anchor_epoch = 0
            if t >= 5. and self.anchor_epoch == 0:
                self.anchor = Anchor(robot.x+1.5, 0.)
                self.anchor_epoch = 1
        elif self.scenario == 'occluded_identity':
            active = 8. <= t < 10.5 or 25. <= t < 37.
            if not active or not self.panel_was_active:
                target = self.models['target_person'].position
                dx = max(.1, target.x-robot.x)
                self.anchor = Anchor(robot.x+1.4, robot.y+(target.y-robot.y)*min(1., 1.4/dx))
            self.panel_was_active = active
        frame = scene_at(self.scenario, t, self.anchor, started=self.start_sec is not None)
        for name, (x, y, z) in frame.poses.items():
            old = self.pending.get(name)
            if old is not None:
                if not old.done():
                    continue
                try:
                    succeeded = bool(old.result().success)
                except Exception:
                    succeeded = False
                if not succeeded:
                    self.errors += 1
                del self.pending[name]
                if name == 'occlusion_panel' and self.scenario == 'occluded_identity':
                    self.panel_sequence.acknowledged(succeeded, self.model_generation)
            if name == 'occlusion_panel' and self.scenario == 'occluded_identity':
                observed = self.models[name].position
                command = self.panel_sequence.next_pose(
                    (observed.x, observed.y, observed.z), (x, y, z), self.model_generation)
                if command is None:
                    continue
                x, y, z = command
            state = EntityState(name=name, reference_frame='world')
            state.pose.position.x, state.pose.position.y, state.pose.position.z = x, y, z
            # Only this synthetic actor turns side-on in the blocked scenario.
            # Its circular collision footprint and programmed path are unchanged.
            yaw = math.pi / 2 if self.scenario == 'blocked_corridor' and name == 'target_person' else 0.
            state.pose.orientation.z, state.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.pending[name] = self.cli.call_async(SetEntityState.Request(state=state))
        self.status_pub.publish(String(data=json.dumps(dict(
            scenario=self.scenario, started=self.start_sec is not None, elapsed=t,
            start_time=self.start_sec,
            phase=frame.phase, anchor=[self.anchor.x, self.anchor.y], service_errors=self.errors))))


def main():
    rclpy.init()
    node = V2ScenarioController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
