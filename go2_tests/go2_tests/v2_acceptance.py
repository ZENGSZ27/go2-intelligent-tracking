"""Serial, real Gazebo V2 event acceptance with independent physical evidence."""
import argparse
from array import array
import base64
from collections import defaultdict, deque
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import traceback

from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import ContactsState
from go2_interfaces.msg import BehaviorState, V2ModelSample
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger

from go2_simulation.v2_scenarios import SCENARIOS
from go2_tests.benchmark_runner import _call_service, _lock_target_near_gt, _spin_sim_time, _wait_stack_ready
from go2_tests.metrics_collector import BenchmarkMonitorNode
from go2_tests.v1_acceptance import owned_simulation
from go2_tests.v2_evaluation import (
    ROBOT_BOX, SHAPES, assign_identity, evaluate, vertical_active, vertical_sweep_active)
from go2_tests.v2_geometry import Pose2D, clearance, swept_clearance_lower_bound
from go2_tests.v2_urdf import camera_bearing, installed_model
from go2_tests.v2_observation_time import pose_at_image
from go2_tests.v2_frames import PhaseFrameWriter


def vector(p):
    q = p.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return [p.position.x, p.position.y, yaw, p.position.z]


class V2Monitor(BenchmarkMonitorNode):
    def __init__(self, trace_path, camera_transform):
        super().__init__(use_sim_time=True, backend_cmd_topic='/cmd_vel_planar')
        self.camera_transform = camera_transform
        self.trace = gzip.open(trace_path, 'wt', encoding='utf-8')
        self.capture = False
        self.original_id = -1
        self.scene = {}
        self.model_vectors = {}
        self.model_history = deque(maxlen=2500)
        self.model_pending = deque(maxlen=128)
        self.model_source_token = None
        self.model_sequence_gaps = 0
        self.model_protocol_errors = 0
        self.frames_dir = trace_path.parent/'frames'/trace_path.name.removesuffix('.jsonl.gz')
        self.frames_seen = {}
        self.frames_saved = set()
        self.frames = PhaseFrameWriter()
        self.rows, self.identities = [], []
        self.contacts = defaultdict(list)
        self.all_contacts = defaultdict(int)
        self.robot_contacts = 0
        self.backend = [0., 0., 0.]
        self.last_original_wall = -math.inf
        self.trace_scan = os.environ.get('GO2_V2_TRACE_SCAN') == '1'
        self.last_scan_trace_ns = -10**9
        self.create_subscription(V2ModelSample, '/v2/evidence/model_samples', self._models,
                                 QoSProfile(depth=128, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(String, '/v2_demo/status', self._scene, 10)
        for name in SHAPES:
            self.create_subscription(ContactsState, '/v2/contacts/'+name,
                                     lambda m, n=name: self._contacts(n, m), 10)
        self.start_cli = self.create_client(Trigger, '/v2_demo/start')

    def elapsed(self):
        start = self.scene.get('start_time')
        return self.sim_time_sec()-start if start is not None else None

    def write(self, kind, **fields):
        if self.capture and self.elapsed() is not None:
            self.trace.write(json.dumps(dict(kind=kind, t=self.elapsed(), wall=time.monotonic(), **fields),
                                        ensure_ascii=False, allow_nan=False, default=float)+'\n')

    def _scene(self, msg):
        self.scene = json.loads(msg.data)
        self.write('phase', status=self.scene)
        if self.scene.get('start_time') is not None:
            while self.model_pending:
                self._capture_models(*self.model_pending.popleft())

    def _contacts(self, name, msg):
        self.all_contacts[name] += 1
        t = self.elapsed()
        if not self.capture or t is None:
            return
        self.contacts[name].append(t)
        hits = [dict(a=s.collision1_name, b=s.collision2_name, depths=list(s.depths))
                for s in msg.states if ('go2_edu::' in s.collision1_name or 'go2_edu::' in s.collision2_name)]
        if hits:
            self.robot_contacts += 1
            self.write('robot_contact', sensor=name, contacts=hits)

    def _on_backend_cmd(self, msg):
        super()._on_backend_cmd(msg)
        self.backend = [float(msg.linear.x), float(msg.linear.y), float(msg.angular.z)]
        self.write('backend', command=self.backend)

    def _on_cmd_vel(self, msg):
        super()._on_cmd_vel(msg)
        self.write('final_command', command=list(self.latest_cmd_vel))

    def _on_behavior(self, msg):
        super()._on_behavior(msg)
        self.write('behavior', state=int(msg.state), id=int(msg.locked_target_id), reason=msg.status_reason)

    def _on_scan(self, msg):
        super()._on_scan(msg)
        if not self.trace_scan or not self.capture or self.elapsed() is None:
            return
        stamp = msg.header.stamp
        stamp_ns = int(stamp.sec)*1_000_000_000 + int(stamp.nanosec)
        if stamp_ns - self.last_scan_trace_ns < 100_000_000:
            return
        ranges = array('f', msg.ranges)
        if sys.byteorder != 'little':
            ranges.byteswap()
        self.last_scan_trace_ns = stamp_ns
        self.write('lidar_scan', stamp_ns=stamp_ns, frame_id=msg.header.frame_id,
                   angle_min=msg.angle_min, angle_increment=msg.angle_increment,
                   range_min=msg.range_min, range_max=msg.range_max,
                   odom=self.latest_odom, ranges_f32le_b64=base64.b64encode(ranges).decode('ascii'))

    def _on_image(self, msg):
        super()._on_image(msg)
        phase = self.scene.get('phase', 'preflight') if self.scene.get('started') else 'preflight'
        if not self.scene or phase in self.frames_saved:
            return
        now = self.sim_time_sec()
        self.frames_seen.setdefault(phase, now)
        if now-self.frames_seen[phase] < .2:
            return
        import numpy as np
        if msg.encoding not in ('rgb8', 'bgr8'):
            raise RuntimeError('Unsupported raw camera encoding for evidence')
        pixels = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width*3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'bgr8':
            pixels = pixels[:, :, ::-1]
        stamp = msg.header.stamp
        self.frames.submit(self.frames_dir/f'{phase}.png', pixels.copy(), phase=phase,
                           image_stamp_ns=int(stamp.sec)*1_000_000_000 + int(stamp.nanosec))
        self.frames_saved.add(phase)

    def _on_detections(self, msg):
        super()._on_detections(msg)
        if not self.capture or self.elapsed() is None or self.original_id < 0:
            return
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        try:
            pose_stamp, vectors = pose_at_image(self.model_history, stamp)
        except ValueError:
            record = dict(t=self.elapsed(), wall=time.monotonic(), original_assignment='unknown',
                          image_stamp=stamp, pose_coverage_missing=True, other_seen=False)
            self.identities.append(record)
            self.write('detections', evidence=record)
            return
        if not all(n in vectors for n in ('go2_edu', 'target_person', 'distractor_person')):
            return
        original = camera_bearing(vectors['go2_edu'], vectors['target_person'], self.camera_transform)
        other = camera_bearing(vectors['go2_edu'], vectors['distractor_person'], self.camera_transform)
        assignments = [(d, assign_identity(d.bearing, original, other)) for d in msg.targets if d.class_name == 'person']
        matched = next((a for d, a in assignments if d.target_id == self.original_id), 'absent')
        if matched == 'original':
            self.last_original_wall = time.monotonic()
        record = dict(t=self.elapsed(), wall=time.monotonic(), original_assignment=matched,
                      image_stamp=stamp, pose_stamp=pose_stamp, pose_coverage_missing=False,
                      other_seen=any(a == 'other' and d.target_id != self.original_id for d, a in assignments),
                      expected_original_bearing=original, expected_other_bearing=other,
                      detections=[dict(id=int(d.target_id), bearing=float(d.bearing), bbox=list(d.bbox),
                                       assignment=a, reid=float(d.reid_similarity)) for d, a in assignments])
        self.identities.append(record)
        self.write('detections', evidence=record)

    def _models(self, msg):
        stamp_ns = msg.stamp.sec*1_000_000_000 + msg.stamp.nanosec
        sequence = int(msg.sequence)
        before = self.model_source_token
        if (stamp_ns < 0 or len(msg.name) != len(msg.pose) or len(set(msg.name)) != len(msg.name)
                or (before is not None and (sequence <= before[0] or stamp_ns <= before[1]))):
            if self.capture:
                self.model_protocol_errors += 1
            return
        if self.capture and before is not None:
            self.model_sequence_gaps += sequence - before[0] - 1
        self.model_source_token = (sequence, stamp_ns)
        self.model_vectors = {n: vector(p) for n, p in zip(msg.name, msg.pose)}
        self.model_history.append((stamp_ns/1e9, self.model_vectors))
        if not self.capture:
            return
        behavior, target = self.latest_behavior, self.latest_target
        wall = time.monotonic()
        fresh = (wall-self.last_original_wall <= .20 and target is not None
                 and target.target_id == self.original_id and target.distance_valid
                 and wall-self._last_target_wall <= .20)
        dispatch = dict(wall=wall, receipt_sim=self.sim_time_sec(),
                        cmd=list(self.latest_cmd_vel or (0., 0., 0.)), backend=self.backend,
                        state=int(behavior.state) if behavior else -1,
                        id=int(behavior.locked_target_id) if behavior else -1, fresh_original=fresh,
                        nav=self.latest_nav_status, phase=self.scene.get('phase'),
                        behavior_reason=behavior.status_reason if behavior else '')
        sample = (stamp_ns, sequence, self.model_vectors, dispatch)
        if self.scene.get('start_time') is None:
            self.model_pending.append(sample)
        else:
            self._capture_models(*sample)

    def _capture_models(self, stamp_ns, sequence, vectors, dispatch):
        t = (stamp_ns-round(self.scene['start_time']*1e9))/1e9
        if t < 0. or 'go2_edu' not in vectors:
            return
        robot = vectors['go2_edu']
        geometry = {n: vectors[n] for n in SHAPES if n in vectors}
        if len(geometry) != len(SHAPES):
            self.write('missing_models', observed=list(geometry))
            return
        rp = Pose2D(*robot[:3])
        planar = {n: clearance(rp, ROBOT_BOX, Pose2D(*p[:3]), SHAPES[n]) for n, p in geometry.items()}
        gaps = {n: gap for n, gap in planar.items() if vertical_active(n, geometry[n][3])}
        lower = {}
        speed = 0.
        if self.rows:
            previous = self.rows[-1]
            if t > previous['t']:
                speed = math.hypot(robot[0]-previous['robot'][0], robot[1]-previous['robot'][1])/(t-previous['t'])
            else:
                speed = previous['speed']
            for n, p in geometry.items():
                pp = previous['geometry'][n]
                if vertical_sweep_active(n, pp[3], p[3]):
                    # Vertical insertion/removal cannot reduce this planar lower bound.
                    prior_gap = clearance(Pose2D(*previous['robot'][:3]), ROBOT_BOX, Pose2D(*pp[:3]), SHAPES[n])
                    lower[n] = swept_clearance_lower_bound(prior_gap, planar[n], Pose2D(*previous['robot'][:3]),
                        rp, Pose2D(*pp[:3]), Pose2D(*p[:3]), ROBOT_BOX, SHAPES[n])
        row = dict(t=t, source_stamp_ns=stamp_ns, source_sequence=sequence,
                   robot=robot, geometry=geometry, gaps=gaps, lower_bounds=lower,
                   speed=speed, **dispatch)
        self.rows.append(row)
        self.write('actual_models', evidence=row)


def no_existing_gazebo(wait_wall=3.):
    deadline = time.monotonic()+wait_wall
    while True:
        live = []
        for p in Path('/proc').iterdir():
            if p.name.isdigit():
                try:
                    state = (p/'stat').read_text().rsplit(')', 1)[1].split()[0]
                    if state != 'Z' and (p/'comm').read_text().strip() in ('gzserver', 'gzclient'):
                        live.append(p.name)
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    pass
        if not live:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError(f'Existing live Gazebo PIDs {live}; leave them untouched and run serially')
        # Group SIGKILL is asynchronous: allow the previous owned server to
        # finish exiting, and never start the next one while it is still live.
        time.sleep(.05)


def provenance():
    command = ['git']
    try:
        commit = subprocess.check_output([*command, 'rev-parse', 'HEAD'], text=True, stderr=subprocess.DEVNULL).strip()
    except subprocess.CalledProcessError:
        windows_git = shutil.which('git.exe')
        if windows_git is None:
            raise RuntimeError('Cannot resolve Windows worktree metadata from WSL')
        command = [windows_git, '-C', subprocess.check_output(['wslpath', '-w', os.getcwd()], text=True).strip()]
        commit = subprocess.check_output([*command, 'rev-parse', 'HEAD'], text=True).strip()
    dirty = bool(subprocess.check_output([*command, 'status', '--porcelain', '--', '.', ':!go2_tests/results/**'], text=True).strip())
    sources = ['go2_navigation/include/go2_navigation/dwa_planner.hpp',
               'go2_navigation/include/go2_navigation/sealed_corridor.hpp',
               'go2_navigation/include/go2_navigation/bypass_prior_guard.hpp',
               'go2_navigation/include/go2_navigation/barrier_cloud_witness.hpp',
               'go2_navigation/src/local_planner_node.cpp',
               'go2_behavior/go2_behavior/behavior_logic.py',
               'go2_perception/go2_perception/reid_extractor.py',
               'go2_perception/go2_perception/identity_motion_guard.py',
               'go2_perception/go2_perception/frame_motion_context.py',
               'go2_perception/go2_perception/reacquire_depth.py',
               'go2_perception/go2_perception/reacquisition_corridor.py',
               'go2_perception/go2_perception/tracker_backend.py',
               'go2_perception/go2_perception/yolo_bytetrack_node.py',
               'go2_simulation/go2_simulation/v2_scenarios.py',
               'go2_interfaces/msg/V2ModelSample.msg',
               'go2_simulation/src/gazebo_v2_model_evidence.cpp',
               'go2_simulation/scripts/v2_scenario_controller.py',
               'go2_simulation/config/gazebo_v2_params.yaml',
               'go2_simulation/worlds/tracking_v2_demo.world', 'go2_bringup/config/v2_mode_overrides.yaml',
               'go2_tests/go2_tests/v2_acceptance.py', 'go2_tests/go2_tests/v2_frames.py',
               'go2_tests/go2_tests/v2_evaluation.py', 'go2_tests/go2_tests/v2_geometry.py',
               'go2_tests/go2_tests/v2_observation_time.py', 'go2_tests/go2_tests/v2_urdf.py']
    return dict(commit=commit, source_dirty=dirty, sha256={p: hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in sources},
                install_base=os.environ.get('GO2_TRACKING_INSTALL_BASE'), build_base=os.environ.get('GO2_TRACKING_BUILD_BASE'),
                domain=os.environ.get('ROS_DOMAIN_ID'), gazebo_master=os.environ.get('GAZEBO_MASTER_URI'),
                fastdds_profile=os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'))


def start_scene_when_tracking(monitor, executor, timeout_wall=1.):
    # BehaviorState and the start service reach the scenario controller on
    # separate DDS endpoints. Retry only that preflight race, never relock.
    deadline = time.monotonic() + timeout_wall
    while time.monotonic() < deadline:
        state = monitor.latest_behavior
        if (state is not None and state.state == BehaviorState.STATE_TRACKING
                and state.locked_target_id == monitor.original_id):
            result = _call_service(executor, monitor.start_cli, Trigger.Request())
            if result.success:
                return
            if result.message != 'Wait for actual entities and manually lock the original first':
                raise RuntimeError(result.message)
        executor.spin_once(timeout_sec=.03)
    raise RuntimeError('Scenario start did not observe stable tracking of the locked target')


def run_scene(scenario, number, duration, output, camera_transform):
    no_existing_gazebo()
    command = ['ros2', 'launch', 'go2_bringup', 'v2_demo.launch.py', 'scenario:='+scenario, 'auto_start:=false']
    log_dir = output/'launch_logs'
    log_dir.mkdir(exist_ok=True)
    trace_path = output/f'{scenario}_run_{number}.jsonl.gz'
    with owned_simulation(command, log_dir/f'{scenario}_run_{number}.log') as process:
        monitor = V2Monitor(trace_path, camera_transform)
        executor = SingleThreadedExecutor()
        executor.add_node(monitor)
        try:
            _wait_stack_ready(monitor, executor, timeout_wall=90.)
            deadline = time.monotonic()+15.
            while time.monotonic() < deadline and (len(monitor.model_vectors) < 9 or len(monitor.all_contacts) < 8):
                executor.spin_once(timeout_sec=.05)
            if process.poll() is not None or len(monitor.all_contacts) != 8:
                raise RuntimeError(f'Scene/contact preflight failed; contacts={dict(monitor.all_contacts)}, models={list(monitor.model_vectors)}')
            # Give the live tracker a short unlocked observation period before
            # the manual-equivalent lock; no actor event clock has started yet.
            if _spin_sim_time(monitor, executor, .5, max_wall=5.) < .5:
                raise RuntimeError('Simulation clock stalled before target enrollment')
            monitor.original_id = _lock_target_near_gt(monitor, executor)
            monitor.capture = True
            start_scene_when_tracking(monitor, executor)
            deadline = time.monotonic()+duration*5.
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
                if process.poll() is not None:
                    raise RuntimeError('Owned launch exited during acceptance')
                if monitor.rows and monitor.rows[-1]['t'] >= duration:
                    break
            monitor.capture = False
            monitor.frames.close()
            report = evaluate(scenario, monitor.rows, monitor.identities, monitor.contacts,
                              monitor.robot_contacts, monitor.original_id, duration)
            report['assertions']['model_source_order_valid'] = monitor.model_protocol_errors == 0
            report['metrics']['model_source_missing_sequences'] = monitor.model_sequence_gaps
            report['metrics']['model_source_max_dispatch_lag_ms'] = max(
                (r['receipt_sim']*1000 - r['source_stamp_ns']/1e6 for r in monitor.rows), default=None)
            report['assertions']['scene_services_succeeded'] = monitor.scene.get('service_errors') == 0
            report['assertions']['single_safety_authority'] = [i.node_name for i in monitor.get_publishers_info_by_topic('/cmd_vel')] == ['safety_supervisor_node']
            report['failure_reasons'] = [k for k, passed in report['assertions'].items() if not passed]
            report['passed'] = not report['failure_reasons']
            report['command'] = command
            return report
        except Exception as error:
            return dict(name=scenario, passed=False, failure_reasons=[str(error)], traceback=traceback.format_exc(),
                        counts=monitor.counts, scene=monitor.scene,
                        contact_heartbeats=dict(monitor.all_contacts), command=command)
        finally:
            monitor.frames.close()
            monitor.trace.close()
            executor.shutdown()
            monitor.destroy_node()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', choices=('all', *SCENARIOS), default='all')
    parser.add_argument('--repetitions', type=int, default=3)
    parser.add_argument('--duration-sec', type=float, default=60.)
    parser.add_argument('--output-dir', required=True)
    args = parser.parse_args(argv)
    if args.duration_sec < 60. or not math.isfinite(args.duration_sec) or args.repetitions < 1:
        parser.error('V2 rounds require >=60 seconds and >=1 repetition')
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        parser.error('Only localhost simulation in a nonzero ROS domain is allowed')
    output = Path(args.output_dir)
    if output.exists() and any(output.iterdir()):
        parser.error('Use a fresh evidence directory; prior runs must not be overwritten')
    output.mkdir(parents=True, exist_ok=True)
    camera_transform, bounds = installed_model(Path(get_package_share_directory('go2_description'))/'urdf/go2_edu.urdf.xacro')
    meta = dict(provenance=provenance(), robot_urdf_bounds=bounds, duration_sec=args.duration_sec,
                repetitions=args.repetitions, safety_margin_m=.10, physical_hardware=False)
    (output/'manifest.json').write_text(json.dumps(meta, indent=2), encoding='utf-8')
    results = []
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        for number in range(1, args.repetitions+1):
            for scene in SCENARIOS if args.scenario == 'all' else (args.scenario,):
                print(f'Running V2 {scene} round {number}, {args.duration_sec:g}s', flush=True)
                try:
                    result = run_scene(scene, number, args.duration_sec, output, camera_transform)
                except Exception as error:
                    result = dict(name=scene, passed=False, failure_reasons=[str(error)], traceback=traceback.format_exc())
                result['round'] = number
                results.append(result)
                (output/f'{scene}_run_{number}.json').write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding='utf-8')
                (output/'report.json').write_text(json.dumps(dict(**meta, rounds=results), indent=2, ensure_ascii=False), encoding='utf-8')
                lines = ['# V2 serial simulation evidence', '',
                         f"Source: `{meta['provenance']['commit']}`; dirty: `{meta['provenance']['source_dirty']}`.", '',
                         'Required surface gap: 0.10 m; robot OBB half size: 0.50 × 0.30 m. No hardware.', '',
                         '| Scene | Round | Pass | Min gap / interval bound (m) | Contacts / overlaps / wrong identity | Result | Recovery (s) | Failed gates |',
                         '|---|---:|:---:|---|---|---|---|---|']
                for recorded in results:
                    m = recorded.get('metrics', {})
                    def format_metric(key):
                        value = m.get(key)
                        return f'{value:.3f}' if value is not None else 'missing'
                    lines.append(f"| {recorded['name']} | {recorded['round']} | {recorded['passed']} | "
                                 f"{format_metric('min_gap_m')} / {format_metric('between_sample_lower_bound_m')} | "
                                 f"{m.get('robot_contact_messages', '?')} / {m.get('geometric_overlap_samples', '?')} / {m.get('wrong_identity_observations', '?')} | "
                                 f"{m.get('result', 'not completed')} | {format_metric('recovery_sec')} | {', '.join(recorded['failure_reasons']) or 'none'} |")
                lines += ['', 'Raw poses use Gazebo physics-source stamps and sequences; callback timing is retained separately. Evidence and commands: `.jsonl.gz`; phase images: `frames/`; owned launch output: `launch_logs/`.',
                          'Interval bounds use linear interpolation between observed poses and are reported separately from sampled distances. Independent live contact sensors are also required.',
                          'One round passing is diagnostic evidence; stable acceptance requires all three scenarios repeated three times and the unchanged V1 nine-round regression.']
                (output/'report.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
                print(('PASS' if result['passed'] else 'FAIL')+': '+str(result.get('metrics', {}))+
                      '; failures='+str(result['failure_reasons']), flush=True)
    except KeyboardInterrupt:
        (output/'interrupted.json').write_text(json.dumps(dict(
            completed_rounds=len(results), next_scene=scene, round=number,
            reason='Operator interrupted this run; unexecuted rounds have no result')),
            encoding='utf-8')
        return 130
    finally:
        rclpy.try_shutdown()
    return 0 if results and all(r['passed'] for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
