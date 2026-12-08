#!/usr/bin/env bash
# V1 Gazebo only: no hardware driver, no global pkill, separate result directory.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
source "$WS_DIR/scripts/env.sh" sim
export ROS_DOMAIN_ID="${GO2_V1_TEST_DOMAIN_ID:-94}"
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI="${GO2_V1_GAZEBO_MASTER_URI:-http://127.0.0.1:11394}"
cd "$WS_DIR"
"$GO2_TRACKING_VENV/bin/python" -s -m go2_tests.v1_acceptance \
    --output-dir "$WS_DIR/go2_tests/results/v1" "$@"
