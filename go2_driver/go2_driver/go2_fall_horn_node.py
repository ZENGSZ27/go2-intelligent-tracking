"""Play a configured recording on the Go2 EDU speaker for each fall alert."""

import json
import time

import rclpy
from go2_interfaces.msg import FallAlert
from rclpy.clock import Clock, ClockType
from rclpy.node import Node


class Go2FallHornNode(Node):
    PLAY_RECORDING = 1002

    def __init__(self):
        super().__init__('go2_fall_horn_node')
        self.declare_parameter('audio_id', '')
        self.declare_parameter('dry_run', False)
        self.audio_id = self.get_parameter('audio_id').value.strip()
        self.dry_run = self.get_parameter('dry_run').value
        if not self.audio_id and not self.dry_run:
            raise ValueError('Configure the Go2 AudioHub recording UUID as audio_id')
        if not self.dry_run:
            from unitree_api.msg import Request, Response

            self.request_type = Request
            self.requests = self.create_publisher(Request, '/api/audiohub/request', 10)
            self.create_subscription(Response, '/api/audiohub/response', self._on_response, 10)
            self.pending: dict[int, tuple[int, float]] = {}
            self.create_timer(0.5, self._expire_requests, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_subscription(FallAlert, '/perception/fall_alert', self._on_alert, 10)

    def _on_alert(self, alert: FallAlert) -> None:
        if self.dry_run:
            self.get_logger().info(f'Dry run: would sound Go2 fall horn for track {alert.track_id}')
            return
        if self.requests.get_subscription_count() == 0:
            self.get_logger().error(f'Go2 AudioHub unavailable for fall track {alert.track_id}')
            return
        request = self.request_type()
        request_id = time.time_ns()
        request.header.identity.id = request_id
        request.header.identity.api_id = self.PLAY_RECORDING
        request.parameter = json.dumps({'unique_id': self.audio_id})
        self.requests.publish(request)
        self.pending[request_id] = (alert.track_id, time.monotonic() + 3.0)

    def _on_response(self, response) -> None:
        identity = response.header.identity
        if identity.api_id != self.PLAY_RECORDING:
            return
        pending = self.pending.pop(identity.id, None)
        if pending is None:
            return
        track_id, _ = pending
        status = response.header.status.code
        if status == 0:
            self.get_logger().info(f'Go2 AudioHub accepted fall horn for track {track_id}')
        else:
            self.get_logger().error(f'Go2 AudioHub returned {status} for fall track {track_id}')

    def _expire_requests(self) -> None:
        now = time.monotonic()
        for request_id, (track_id, deadline) in list(self.pending.items()):
            if now >= deadline:
                del self.pending[request_id]
                self.get_logger().error(f'Go2 AudioHub did not acknowledge fall track {track_id}')


def main(args=None):
    rclpy.init(args=args)
    try:
        node = Go2FallHornNode()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
