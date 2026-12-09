# V2 First Simulation Implementation Plan

> **For agentic workers:** Execute inline in this chat; retain the independent worktree and review each task before continuing. User authorization covers the requested diagnosis, minimal fixes, tests and serial acceptance.

**Goal:** Reuse existing DWA, recovery and ReID to pass three V2 scenarios three times each, then the original nine V1 rounds.

**Architecture:** A V2-only parameter overlay enables hard-clearance and bounded canonical-identity recovery. A dedicated scenario controller moves real Gazebo entities; a separate monitor measures actual poses, contacts and selected identities. Existing inference, planning, smoothing and safety nodes remain the runtime chain.

**Tech Stack:** ROS 2 Humble, Gazebo Classic 11, C++17/Eigen, Python/rclpy/pytest, existing PyTorch YOLO/ByteTrack/ReID.

## 1. Isolated merged-main baseline

- [x] Fetch and verify GitHub main `6bc3df0`; create/attach `feat/v2-first-sim-acceptance` under Codex worktrees.
- [x] Build 14 packages into `~/go2_v2_ws` using `run-task.sh build --cmake-force-configure`.
- [ ] Run `run-task.sh test`, inspect every package and preserve logs in `go2_tests/results/v2_baseline/`.

## 2. V2 bounded identity recovery

Files: `go2_behavior/go2_behavior/{behavior_logic,behavior_manager_node}.py`, `go2_behavior/test/test_behavior_fsm.py`.

- [ ] Add regression with a locked target 7, missing frame and a new canonical ID 22 with `reid_similarity=1.0`; strict recovery must never lock 22. Old behavior must exhibit the failure before the fix.
- [ ] Add deterministic steady-clock tests: loss at steady 10.0, repeated empty detections and safety pause/resume, target returns at 15.001; assert IDLE and lock -1. A return at 14.9 must restore 7. Cached fused observations must not count as new visible detections.
- [ ] Add `strict_v2_recovery: bool=False` and `v2_recovery_timeout_sec: float=5.0`; latch one deadline on first missing canonical detection, check before reacquisition, clear only after a timely original observation or explicit unlock/manual lock. Keep V1 logic unchanged.
- [ ] In strict mode, rely on existing perception canonical remapping and reject automatic cross-canonical selection. Run all behavior tests and commit.

## 3. DWA hard geometry

Files: `go2_navigation/include/go2_navigation/dwa_planner.hpp`, `go2_navigation/src/local_planner_node.cpp`, `go2_navigation/test/test_go2_navigation.cpp`.

- [ ] Add boxed-corridor and close-crossing rollouts. Independently sample returned paths against full footprint; a penetrating escape must fail on old code.
- [ ] Add `strict_v2_safety: bool=False`, `hard_clearance_m: double=.15`; in strict mode reject physical/static margin violations even in escape search, and never shrink robot or obstacle radius. Escape search must skip infeasible evaluations.
- [ ] Verify a blocked corridor returns a safe zero and a feasible side passage remains available. Run original and new navigation tests, including V1, then commit.

## 4. Isolated mode parameters

Files: `go2_bringup/config/v2_mode_overrides.yaml`, `go2_bringup/launch/{tracking_sim.launch.py,launch_helpers.py}`, optional overrides in control/behavior/navigation launch files; launch-contract regression.

- [ ] Select overlay only when `planner_mode == 'v2_dwa'`; optional override paths are empty for V1 and other modes.
- [ ] Overlay sets canonical recovery/5 s, planner strict/.15 and footprint circles ±.20/.43, behavior gating, tracking `d_ref=1.60`. Do not override command/scan watchdogs or safety parameters.
- [ ] Expand launch parameters without starting hardware; assert V1 base values and V2 selected values. Run V1 control-chain regressions and commit.

## 5. Independent actual-geometry metrics

Files: `go2_tests/go2_tests/v2_geometry.py`, `go2_tests/test/test_v2_geometry.py`.

- [ ] Define immutable `Pose2D(x,y,yaw)` and `Box2D(half_x,half_y)` / `Circle2D(radius)` data. Expose `clearance(robot_pose,robot_box,obstacle_pose,shape)` with signed OBB separation / Euclidean edge distance; overlap is never positive.
- [ ] Test rotated rectangles, corner distance, circle tangency, containment, and a rectangle overlap missed by the former small robot circle. Implement SAT plus vertex-to-edge distance and circle-to-local-box distance.
- [ ] Record sample interval and conservative inter-sample bound from displacement/rotation. Missing actual model states or sensor heartbeats fails evidence coverage.

## 6. Real Gazebo event scene

Files: `go2_simulation/worlds/tracking_v2_demo.world`, `go2_simulation/go2_simulation/v2_scenarios.py`, `go2_simulation/scripts/v2_scenario_controller.py`, `go2_bringup/launch/v2_demo.launch.py`, install declarations/tests.

- [ ] Reuse existing arena/person mesh and red torso vest; add a corridor, liftable low gate and full-height occlusion panel. Attach contact sensors to scene collision links and publish one dedicated contacts stream.
- [ ] Add pure phase functions for the three 60 s scenes and tests for safe initial placement, stationary gate timing and short/long occlusion durations. Use SetEntityState only for actors, actual ModelStates for assessment.
- [ ] Add an explicit default-on legacy actor switch to the existing simulator; the V2 demo disables it and owns its target/GT. V1 default remains identical.
- [ ] Publish scene phase and readiness; allow one initial human-style lock. Never publish perception results or cmd_vel from the scenario controller.

## 7. V2 runner and evidence

Files: `go2_tests/go2_tests/v2_acceptance.py`, `go2_tests/scripts/run_v2_acceptance.sh`, tests for assertion/report failures.

- [ ] Reuse V1 `owned_simulation`; start exactly one demo launch. Collect actual ModelStates, ContactsState heartbeats, current detections, target, behavior, final/backend commands and phase markers.
- [ ] Validate all shared safety/identity conditions and scenario-specific actual bypass, blocked stop/resume, timely original recovery and terminal timeout. Use the design's fixed numbers; insufficient event coverage fails.
- [ ] Persist each round immediately with metrics, failure reasons, timestamps, source/build/config provenance, raw data and owned launch logs.
- [ ] Run short diagnostic/preflight rounds; retain failures, fix only demonstrated causes with regression tests, then full build/tests/self-review and freeze a commit.

## 8. Serial acceptance and V1 regression

- [ ] Run `run_v2_acceptance.sh --scenario all --repetitions 3 --duration-sec 60 --output-dir <fresh>` on the frozen candidate; inspect all 9 results. Continue diagnosis if any fails.
- [ ] With the same source/build and no concurrent Gazebo, run `run_v1_acceptance.sh --scenario all --duration-sec 60 --repetitions 3 --stability --padded-redetection --sim-mode kinematic --target-speed-mps .20 --output-dir <fresh>`; all 9 original gates must pass.
- [ ] Verify source/mode isolation, artifact completeness and local main/old worktrees unchanged. Save exact launch/test commands, add final report, commit and report genuine limits. Do not claim stability from a single pass.
