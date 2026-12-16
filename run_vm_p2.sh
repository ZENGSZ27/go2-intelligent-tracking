#!/usr/bin/env bash
set -e
export GO2_P2_DOMAIN_ID="${GO2_P2_DOMAIN_ID:-$((105 + RANDOM % 60))}"
source "$HOME/go2_p2/vm_env.sh" sim
cd "$HOME/go2_p2"
exec python3 "$HOME/go2_p2/vm_p2_demo.py" "$@"
