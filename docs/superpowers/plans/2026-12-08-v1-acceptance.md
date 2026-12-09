# V1 Acceptance Implementation Plan

**Goal:** Deliver a reproducible V1 baseline for visible-person tracking, camera/LiDAR range fusion, safety-zone stopping, explicit operator controls, and locked-by-default real hardware transmission.

**Architecture:** Retain the existing ROS 2 chain. Make the V1 target-loss policy explicit and separate from V2 recovery. Safety stops bypass normal velocity smoothing. Preserve the V2/V3 defaults and historical benchmark reports. Physical Ethernet, calibration and floor acceptance remain hardware-pending.

**Tech Stack:** ROS 2 Humble, Python, C++17, pytest/gtest, Gazebo Classic, Git.

## Acceptance and change boundaries

- Manual lock before following; V1 target loss stops and unlocks without predicted motion, search or automatic ReID switching.
- Pause, idle, estop, fault and missing/stale behavior or command input produce zero commands without a smoothing tail.
- Malformed scans do not refresh the 500 ms sensor watchdog or clear obstacle latches; valid +inf ranges still represent clear space.
- Failed hardware StopMove is reported as failure and retried; TX interlock remains false by default.
- V1 simulation covers straight/curved tracking and runtime safety/behavior transitions; motion commands are never sent to physical hardware during automated checks.
- Preserve main at initial import until reviewed commits are ready; push an isolated fix/v1-acceptance branch and create a reviewable PR. Do not claim physical acceptance or rewrite V2/V3 results.

## Task 1 — Reproduce and fix stop semantics

- [x] Run the existing full unit suite as baseline in ~/go2_v1_acceptance_ws.
- [x] Add failing tests in go2_control/test/test_velocity_smoother.cpp for pause/idle/stale behavior/stale command and restart from zero.
- [x] Update arbitrateSmootherInput in go2_control/include/go2_control/velocity_smoother.hpp; run gtests before committing.
- [x] Add failing StopMove acknowledgement and invalid-scan tests in go2_driver/test/test_sport_driver.py and go2_safety/test/test_safety_supervisor.py; fix only the reproduced paths and verify the complete package tests.

## Task 2 — Isolate the V1 behavior policy

- [x] Add behavior tests for target loss, no silent ID switch, no-target start, rejected search, and manual restart after loss.
- [x] Implement enable_target_recovery with the existing default true; wire false through real and simulation V1 launches.
- [x] Test launch bindings and preserve non-V1 launch defaults.

## Task 3 — Reproducible V1 acceptance and handoff

- [x] Add a V1 acceptance command with isolated results and process-owned cleanup, selecting the V1 planner and behavior profile explicitly.
- [x] Run full build/unit tests, ROS integration checks and applicable Gazebo scenarios; publish measured results with environment/commit metadata and explicit hardware-pending items.
- [x] Update README and a V1 acceptance guide with exact launch commands, criteria, known limitations and Git baseline.
- [x] Review the complete diff, fix important review findings and commit logical groups.
- [x] Push the branch and open/attach the V1 acceptance PR: https://github.com/ZENGSZ27/go2-intelligent-tracking/pull/1
