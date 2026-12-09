#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
source "$WS_DIR/scripts/env.sh" sim
export ROS_DOMAIN_ID="${GO2_V2_TEST_DOMAIN_ID:-98}"
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI="${GO2_V2_GAZEBO_MASTER_URI:-http://127.0.0.1:11498}"
bash "$WS_DIR/scripts/prepare_sim_network.sh" --domain-id "$ROS_DOMAIN_ID"
cd "$WS_DIR"
exec "$GO2_TRACKING_VENV/bin/python" -s -m go2_tests.v2_acceptance "$@"
