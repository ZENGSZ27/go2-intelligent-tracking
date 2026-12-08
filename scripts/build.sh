#!/usr/bin/env bash
# Build go2_intelligent_tracking packages inside WSL2 Ubuntu-22.04 using native ext4 build/install paths.
set -euo pipefail

if [[ -r /etc/os-release ]] && [[ "$(. /etc/os-release && echo "${VERSION_ID:-}")" != "22.04" ]]; then
    if [[ -t 0 ]]; then
        exec wsl.exe -d Ubuntu-22.04 -e /bin/bash "$0" "$@"
    else
        exec wsl.exe -d Ubuntu-22.04 -e /bin/bash "$0" "$@" </dev/null
    fi
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

# shellcheck disable=SC1091
source "$SCRIPT_DIR/env.sh" build

mkdir -p "$GO2_TRACKING_BUILD_BASE" "$GO2_TRACKING_INSTALL_BASE"

colcon build \
    --base-paths "$WS_DIR" \
    --build-base "$GO2_TRACKING_BUILD_BASE" \
    --install-base "$GO2_TRACKING_INSTALL_BASE" \
    --symlink-install \
    "$@"
