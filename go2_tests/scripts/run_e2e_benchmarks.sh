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

export PYTHONNOUSERSITE=1
# shellcheck disable=SC1091
source "$WS_DIR/scripts/env.sh" sim
export PYTHONNOUSERSITE=1
export ROS_DOMAIN_ID="${GO2_E2E_DOMAIN_ID:-93}"
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11393}"

mkdir -p "$PKG_DIR/results"

exec "$GO2_TRACKING_VENV/bin/python" -s -m go2_tests.benchmark_runner \
    --output-dir "$PKG_DIR/results" \
    "$@"
