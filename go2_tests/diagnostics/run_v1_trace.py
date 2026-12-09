"""One owned V1 simulation with synchronized telemetry and an independent image receiver."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

from geometry_msgs.msg import Twist
from std_msgs.msg import String
import go2_tests.v1_acceptance as acceptance


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--scenario', choices=('straight', 'curve', 'stop_and_go'), required=True)
    parser.add_argument('--duration-sec', type=float, default=60.)
    args = parser.parse_args()
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=True)
    base = acceptance.BenchmarkMonitorNode

    class Trace(base):
        def __init__(self, *a, **k):
            self.rows, self.window, self.active = [], {}, False
            self.receiver = self.receiver_log = None
            super().__init__(*a, **k)
            for name in ('tracking', 'planning'):
                self.create_subscription(Twist, f'/{name}/cmd_vel',
                                         lambda m, n=name: self.velocity(n, m), 5)
            self.create_subscription(Twist, '/go2/cmd_vel_backend',
                                     lambda m: self.velocity('bridge', m), 5)
            self.create_subscription(String, '/sim/motion_diagnostics',
                                     lambda m: self.event('adapter', m.data), 10)

        def event(self, key, *values):
            if self.active:
                self.rows.append((time.monotonic(), key, *values))

        def velocity(self, key, msg):
            self.event(key, msg.linear.x, msg.linear.y, msg.angular.z)

        def _on_image(self, msg):
            self.event('image_stamp', msg.header.stamp.sec, msg.header.stamp.nanosec)
            super()._on_image(msg)

        def _on_target(self, msg):
            self.event('target', msg.distance, msg.bearing, msg.velocity.x, msg.velocity.y,
                       msg.distance_valid, msg.tracking_status)
            super()._on_target(msg)

        def _on_target_gt(self, msg):
            self.event('ground_truth', msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                       msg.pose.position.x, msg.pose.position.y)
            super()._on_target_gt(msg)

        def _on_behavior(self, msg):
            self.event('behavior', msg.state_name, msg.status_reason)
            super()._on_behavior(msg)

        def _on_safety(self, msg):
            self.event('safety', msg.active_reason, msg.safe_to_move, msg.cmd_timeout,
                       msg.sensor_timeout, msg.estop_active)
            super()._on_safety(msg)

        def _on_odom(self, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.event('odom', p.x, p.y, q.z, q.w, msg.twist.twist.linear.x)
            super()._on_odom(msg)

        def _on_control_cmd(self, msg):
            self.velocity('control', msg)
            super()._on_control_cmd(msg)

        def _on_cmd_vel(self, msg):
            self.velocity('final', msg)
            super()._on_cmd_vel(msg)

        def _on_backend_cmd(self, msg):
            self.velocity('backend', msg)
            super()._on_backend_cmd(msg)

        def start_window(self, *a, **k):
            super().start_window(*a, **k)
            self.window = {'wall_start': time.monotonic(), 'sim_start': self.sim_time_sec()}
            self.active = True
            self.receiver_log = (out / 'image_receiver.log').open('w')
            self.receiver = subprocess.Popen([
                sys.executable, str(Path(__file__).with_name('image_timing_probe.py')),
                '--output', str(out / 'image_receiver.csv'),
                '--duration-sec', str(args.duration_sec * 5.)],
                stdout=self.receiver_log, stderr=subprocess.STDOUT)

        def stop_window(self, *a, **k):
            self.active = False
            self.window.update(wall_end=time.monotonic(), sim_end=self.sim_time_sec())
            super().stop_window(*a, **k)
            self.close_receiver()
            (out / 'trace.json').write_text(json.dumps(
                {'window': self.window, 'samples': self.rows}, separators=(',', ':')))

        def close_receiver(self):
            if self.receiver is not None:
                self.receiver.terminate()
                try:
                    self.receiver.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    self.receiver.kill()
                    self.receiver.wait(timeout=3.)
                self.window['independent_receiver_exit_code'] = self.receiver.returncode
                self.receiver = None
            if self.receiver_log is not None:
                self.receiver_log.close()
                self.receiver_log = None

        def destroy_node(self):
            self.close_receiver()
            if self.active:
                self.active = False
                self.window.update(wall_end=time.monotonic(), incomplete=True)
                (out / 'trace_incomplete.json').write_text(json.dumps(
                    {'window': self.window, 'samples': self.rows}, separators=(',', ':')))
            return super().destroy_node()

    acceptance.BenchmarkMonitorNode = Trace
    return acceptance.main([
        '--scenario', args.scenario, '--duration-sec', str(args.duration_sec),
        '--repetitions', '1', '--stability', '--padded-redetection', '--sim-mode', 'kinematic',
        '--target-speed-mps', '.20', '--output-dir', str(out / 'report')])


if __name__ == '__main__':
    raise SystemExit(main())
