#!/usr/bin/env bash
# Run headless Gazebo end-to-end simulation & quantitative benchmark suite inside WSL2 Ubuntu-22.04.
set -euo pipefail

if [[ -r /etc/os-release ]] && [[ "$(. /etc/os-release && echo "${VERSION_ID:-}")" != "22.04" ]]; then
    if [[ -t 0 ]]; then
        exec wsl.exe -d Ubuntu-22.04 -e /bin/bash "$0" "$@"
    else
        exec wsl.exe -d Ubuntu-22.04 -e /bin/bash "$0" "$@" </dev/null
    fi
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/.." && pwd)"

_cleanup_sim() {
    pkill -9 -f gzserver 2>/dev/null || true
    pkill -9 -f gzclient 2>/dev/null || true
    pkill -9 -f "ros2 launch" 2>/dev/null || true
    pkill -9 -f quadruped_controller_node 2>/dev/null || true
    pkill -9 -f robot_state_publisher 2>/dev/null || true
    pkill -9 -f yolo_bytetrack_node 2>/dev/null || true
    pkill -9 -f lidar_scan_node 2>/dev/null || true
    pkill -9 -f camera_lidar_fusion_node 2>/dev/null || true
    pkill -9 -f behavior_manager_node 2>/dev/null || true
    pkill -9 -f local_planner_node 2>/dev/null || true
    pkill -9 -f tracking_controller_node 2>/dev/null || true
    pkill -9 -f velocity_smoother_node 2>/dev/null || true
    pkill -9 -f safety_supervisor_node 2>/dev/null || true
    pkill -9 -f gesture_node 2>/dev/null || true
    pkill -9 -f dashboard_bridge_node 2>/dev/null || true
    pkill -9 -f sim_state_adapter 2>/dev/null || true
    pkill -9 -f sim_motion_adapter 2>/dev/null || true
    pkill -9 -f target_actor_controller 2>/dev/null || true
    pkill -9 -f dynamic_obstacle_manager 2>/dev/null || true
    pkill -9 -f controller_server 2>/dev/null || true
    pkill -9 -f bt_navigator 2>/dev/null || true
    pkill -9 -f collision_monitor 2>/dev/null || true
}

trap _cleanup_sim EXIT INT TERM
_cleanup_sim

export PYTHONNOUSERSITE=1
# shellcheck disable=SC1091
source "$WS_DIR/scripts/env.sh" sim
export PYTHONNOUSERSITE=1
export ROS_DOMAIN_ID="${GO2_E2E_DOMAIN_ID:-93}"
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11393}"

mkdir -p "$PKG_DIR/results"

"$GO2_TRACKING_VENV/bin/python" -s -m go2_tests.benchmark_runner \
    --output-dir "$PKG_DIR/results" \
    "$@"
