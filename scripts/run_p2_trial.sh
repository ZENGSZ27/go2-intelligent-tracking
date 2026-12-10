#!/usr/bin/env bash
# Reproducible single P2 trial; never starts hardware and never kills unrelated processes.
set -euo pipefail

if (( $# < 2 || $# > 6 )); then
    echo "Usage: bash scripts/run_p2_trial.sh SCENARIO OUTPUT_DIR [DURATION_SIM_S] [person|board] [LIGHT_LABEL] [WORLD_PATH]" >&2
    exit 2
fi
scenario="$1"
out="$(realpath -m "$2")"
duration="${3:-60}"
mode="${4:-person}"
light="${5:-normal}"
world="${6:-}"
if [[ -e "$out" ]]; then
    echo "Refusing to overwrite: $out" >&2
    exit 2
fi

repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo"
export GO2_TRACKING_BUILD_BASE="${GO2_TRACKING_BUILD_BASE:-$HOME/go2_p2_ws/build}"
export GO2_TRACKING_INSTALL_BASE="${GO2_TRACKING_INSTALL_BASE:-$HOME/go2_p2_ws/install}"
source scripts/env.sh sim
export ROS_DOMAIN_ID="${GO2_P2_DOMAIN_ID:-98}"
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI="${GO2_P2_GAZEBO_MASTER_URI:-http://127.0.0.1:11499}"
export PYTHONPATH="$repo/go2_tests:${PYTHONPATH:-}"
exec 8>"${TMPDIR:-/tmp}/go2-p2-${UID}.lock"
if ! flock -n 8; then
    echo "Another P2 trial holds the single-Gazebo lock." >&2
    exit 1
fi
if ps -C gzserver -C gzclient -o stat= | grep -qE '^[^Z ]'; then
    echo "Gazebo is already running. Close that run first; P2 tests must be serial." >&2
    exit 1
fi
mkdir -p -- "$out"
export ROS_LOG_DIR="$out/ros_logs"
launch_pid=
recorder_pid=
safety_probe_pid=
cleanup() {
    if [[ -n "$safety_probe_pid" ]]; then
        kill -TERM "$safety_probe_pid" 2>/dev/null || true
        wait "$safety_probe_pid" 2>/dev/null || true
    fi
    if [[ -n "$recorder_pid" ]]; then
        kill -TERM -- "-$recorder_pid" 2>/dev/null || true
        wait "$recorder_pid" 2>/dev/null || true
    fi
    if [[ -n "$launch_pid" ]]; then
        kill -INT -- "-$launch_pid" 2>/dev/null || true
        for unused in {1..20}; do
            kill -0 -- "-$launch_pid" 2>/dev/null || break
            sleep 0.25
        done
        if kill -0 -- "-$launch_pid" 2>/dev/null; then
            kill -TERM -- "-$launch_pid" 2>/dev/null || true
            sleep 1
            kill -KILL -- "-$launch_pid" 2>/dev/null || true
        fi
        wait "$launch_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
follow_distance="${GO2_P2_FOLLOW_DISTANCE_M:-2.2}"
target_height="${GO2_P2_TARGET_HEIGHT_M:-1.70}"
range_mode="${GO2_P2_RANGE_MODE:-monocular}"
world_args=()
if [[ -n "${GO2_P2_STATIC_X_M:-}" ]]; then world_args+=("static_x_m:=$GO2_P2_STATIC_X_M"); fi
if [[ -n "$world" ]]; then world_args+=("world:=$world"); fi
setsid ros2 launch go2_bringup p2_demo.launch.py "scenario:=$scenario" "target_mode:=$mode" "range_mode:=$range_mode" \
    "${world_args[@]}" "follow_distance_m:=$follow_distance" "target_height_m:=$target_height" \
    headless:=true auto_start:=false >"$out/launch.log" 2>&1 </dev/null &
launch_pid=$!

if [[ "$scenario" != static ]]; then
# Do not enable motion before we receive a valid stamped monocular target.
python3 - "$launch_pid" >"$out/ready.log" 2>&1 <<'PY_READY'
import os
import sys
import time

import rclpy
from go2_interfaces.msg import TargetState

rclpy.init()
node = rclpy.create_node('p2_trial_ready')
ready = False

def on_target(message):
    global ready
    ready = (message.distance_valid and message.target_id > 0
             and message.tracking_status == TargetState.STATUS_TRACKING)

sub = node.create_subscription(TargetState, '/p2/target', on_target, 10)
deadline = time.monotonic() + 90.0
try:
    while not ready and time.monotonic() < deadline:
        os.kill(int(sys.argv[1]), 0)
        rclpy.spin_once(node, timeout_sec=0.20)
    if not ready:
        raise SystemExit('No valid monocular target within 90 s')
    print('Valid target received')
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
PY_READY
fi

p2_service() {
    local stage="$1"
    python3 - "$stage" <<'PY_SERVICE'
import json
import sys
import time

import rclpy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

stage = sys.argv[1]
rclpy.init()
node = rclpy.create_node('p2_trial_' + stage)
confirmed = False
last = {}

def observe(msg):
    global confirmed, last
    try:
        last = json.loads(msg.data)
        confirmed = (last.get('state') == 'FOLLOW' if stage == 'enable'
                     else last.get('running') is True and last.get('placement_ack') is True)
    except (json.JSONDecodeError, AttributeError):
        return

topic = '/p2/state' if stage == 'enable' else '/p2/fixture/phase'
sub = node.create_subscription(String, topic, observe, 10)
kind, service = (SetBool, '/p2/enable') if stage == 'enable' else (Trigger, '/p2/fixture/start')
client = node.create_client(kind, service)
try:
    if not client.wait_for_service(timeout_sec=15.0):
        raise SystemExit('Service unavailable: ' + service)
    req = kind.Request()
    if stage == 'enable':
        req.data = True
    future = client.call_async(req)
    deadline = time.monotonic() + 23.0
    while not confirmed and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.10)
        if future.done():
            result = future.result()
            if result and not result.success:
                raise SystemExit(result.message)
    if not confirmed:
        raise SystemExit('Unconfirmed ' + stage + ': ' + repr(last))
    print('Confirmed', stage, last)
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
PY_SERVICE
}
if [[ "$scenario" != static ]]; then
    p2_service enable >"$out/enable.log" 2>&1
fi

setsid python3 -m go2_tests.p2_record --duration "$duration" --scenario "$scenario" \
    --light "$light" --output "$out/evidence" --reference "$follow_distance" \
    --target-mode "$mode" --range-mode "$range_mode" --ready-file "$out/recorder-ready" >"$out/record.log" 2>&1 </dev/null &
recorder_pid=$!
recorder_wait_ticks=140
# Static/light tests have no valid-target wait to absorb Gazebo cold-start time.
if [[ "$scenario" == static ]]; then recorder_wait_ticks=420; fi
for ((attempt=0; attempt<recorder_wait_ticks; attempt++)); do
    [[ -e "$out/recorder-ready" ]] && break
    kill -0 "$recorder_pid" 2>/dev/null || break
    sleep .25
done
if [[ ! -e "$out/recorder-ready" ]]; then
    echo "Recorder not ready; see $out/record.log" >&2
    exit 1
fi
if [[ "${GO2_P2_TEST_ESTOP:-0}" == 1 ]]; then
    python3 scripts/p2_estop_probe.py "$out/estop.json" >"$out/estop.log" 2>&1 </dev/null &
    safety_probe_pid=$!
fi
p2_service start >"$out/fixture.log" 2>&1
wait "$recorder_pid"
recorder_pid=
if [[ -n "$safety_probe_pid" ]]; then
    wait "$safety_probe_pid"
    safety_probe_pid=
fi
printf 'P2 run finished; see %s\n' "$out/evidence"
