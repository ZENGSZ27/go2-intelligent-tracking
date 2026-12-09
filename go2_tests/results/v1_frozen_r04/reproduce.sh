#!/usr/bin/env bash
# Run from accepted source or its documentation-only descendant. Never starts hardware.
set -euo pipefail
expected=2252f38bd4f89703cc0c5d3c68a93e6119f7ddd9
repo_git() {
  if git rev-parse --git-dir >/dev/null 2>&1; then
    git "$@"
  else
    git.exe -C "$(wslpath -w "$PWD")" "$@"
  fi
}
repo_git merge-base --is-ancestor "$expected" HEAD
source_diff="$(repo_git diff "$expected" -- . ':!README.md' ':!docs/**' ':!go2_tests/results/**')"
[[ -z "$source_diff" ]] || { echo "Production source differs from $expected" >&2; exit 2; }
dirty="$(repo_git status --porcelain -- . ':!go2_tests/results/**')"
[[ -z "$dirty" ]] || { echo 'Commit or preserve local changes before a frozen rerun' >&2; exit 2; }
if [[ "${1:-}" == '--check-only' ]]; then
  echo "Accepted production source verified against $expected"
  exit 0
fi
export GO2_TRACKING_BUILD_BASE="$HOME/go2_v1_independent_ws/build"
export GO2_TRACKING_INSTALL_BASE="$HOME/go2_v1_independent_ws/install"
export GO2_TRACKING_LOG_BASE="$HOME/go2_v1_independent_ws/log"
export PYTEST_ADDOPTS='-p no:anyio'
export GO2_V1_TEST_DOMAIN_ID=98
export GO2_V1_GAZEBO_MASTER_URI=http://127.0.0.1:11498
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/go2_bringup/config/fastdds_sim.xml"
unset RMW_FASTRTPS_PUBLICATION_MODE RMW_FASTRTPS_USE_QOS_FROM_XML LD_PRELOAD
unset GO2_FUSION_TRACE GO2_CAMERA_PUBLISH_TRACE GO2_PIPELINE_PUBLISH_TRACE
bash scripts/build.sh
bash go2_tests/scripts/run_all_unit_tests.sh
bash go2_tests/scripts/run_v1_acceptance.sh \
  --scenario all --duration-sec 60 --repetitions 3 --stability --padded-redetection \
  --sim-mode kinematic --target-speed-mps .20 \
  --output-dir "go2_tests/results/v1_frozen_r04_reproduction_$(date -u +%Y%m%dT%H%M%SZ)"
