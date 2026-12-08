#!/usr/bin/env bash
# Build all packages in go2_intelligent_tracking and run colcon test with strict 0-fail/error/skip assertions.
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
LOG_BASE="${GO2_TRACKING_LOG_BASE:-$HOME/go2_tracking_ws_build/log}"

export PYTHONNOUSERSITE=1
export PYTEST_ADDOPTS="-p no:anyio"
pytest_args=(--pytest-args " -p" no:anyio)
case "${1:-}" in
    "") ;;
    --cpu) pytest_args+=(" -m" "not cuda") ;;
    *) echo "Usage: $0 [--cpu]" >&2; exit 2 ;;
esac
if (( $# > 1 )); then
    echo "Usage: $0 [--cpu]" >&2
    exit 2
fi

echo "[1/3] Building all packages in $WS_DIR..."
"$WS_DIR/scripts/build.sh" --cmake-args -DBUILD_TESTING=ON

# shellcheck disable=SC1091
source "$WS_DIR/scripts/env.sh" sim

export PYTHONNOUSERSITE=1
export ROS_DOMAIN_ID="${GO2_TEST_DOMAIN_ID:-98}"
export ROS_LOCALHOST_ONLY=1

mkdir -p "$LOG_BASE"

echo "[2/3] Running colcon test across all workspace packages (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)..."
colcon \
    --log-base "$LOG_BASE" \
    test \
    --base-paths "$WS_DIR" \
    --build-base "$GO2_TRACKING_BUILD_BASE" \
    --install-base "$GO2_TRACKING_INSTALL_BASE" \
    --executor sequential \
    --event-handlers console_cohesion+ \
    "${pytest_args[@]}"

echo "[3/3] Verifying colcon test-result summary (0 failures / 0 errors / 0 skipped)..."
colcon test-result --test-result-base "$GO2_TRACKING_BUILD_BASE" --all

"$GO2_TRACKING_VENV/bin/python" -s - "$GO2_TRACKING_BUILD_BASE" <<'PYEOF'
import os
import sys
import xml.etree.ElementTree as ET

build_base = sys.argv[1]
total_tests = 0
total_failures = 0
total_errors = 0
total_skipped = 0
pkg_stats = {}

for pkg in sorted(os.listdir(build_base)):
    pkg_dir = os.path.join(build_base, pkg)
    if not os.path.isdir(pkg_dir):
        continue
    tests = failures = errors = skipped = 0
    for root, _dirs, files in os.walk(pkg_dir):
        for fn in files:
            if not fn.endswith('.xml'):
                continue
            path = os.path.join(root, fn)
            try:
                tree = ET.parse(path)
                r = tree.getroot()
            except ET.ParseError:
                continue
            suites = [r] if r.tag == 'testsuite' else list(r.findall('.//testsuite'))
            for s in suites:
                tests += int(float(s.attrib.get('tests', 0)))
                failures += int(float(s.attrib.get('failures', 0)))
                errors += int(float(s.attrib.get('errors', 0)))
                skipped += int(float(s.attrib.get('skipped', 0))) + int(float(s.attrib.get('disabled', 0)))
    if tests > 0 or failures > 0 or errors > 0:
        pkg_stats[pkg] = (tests, failures, errors, skipped)
        total_tests += tests
        total_failures += failures
        total_errors += errors
        total_skipped += skipped

for pkg, (t, f, e, s) in sorted(pkg_stats.items()):
    print(f'  {pkg:20s}: tests={t:3d}, failures={f}, errors={e}, skipped={s}')

print(f'TOTAL: packages={len(pkg_stats)}, tests={total_tests}, failures={total_failures}, errors={total_errors}, skipped={total_skipped}')
if total_tests == 0 or total_failures > 0 or total_errors > 0 or total_skipped > 0:
    sys.exit(1)
PYEOF
