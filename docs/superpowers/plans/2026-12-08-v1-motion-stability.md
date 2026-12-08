# V1 Motion Stability Plan

**Goal:** Continue improving V1 until sustained target following is stable and motion is smooth, with measured timing and velocity continuity rather than only average FPS or tracking occupancy.

**Baseline:** `v1.0.0-rc.1` / `4447785`, existing `fix/v1-acceptance` worktree and PR #1. Preserve stop-on-loss, hardware TX lock, watchdog thresholds and immediate safety stops. Physical motion remains unverified until a robot is available and the corresponding preflight can be performed.

## Reproduced evidence

- Pure C++ replay: a constant 0.01 m/s target produces zero output for all 250 steps. Output deadband resets the integrated velocity each step.
- At 0.10 m/s, the first nonzero output jumps to 0.006 m/s and produces 15 m/s^3 sampled jerk despite the configured 6 m/s^3 limit.
- Existing Gazebo logs contain BEHAVIOR_TIMEOUT/NO_TARGET transitions during otherwise successful V1 tracking. Average frequency and tracking-state occupancy do not measure these command interruptions.

## Work

- [x] Add failing low-speed and sampled-output continuity tests; correct the smoother at the reproduced source, then verify regular and safety-stop tests.
- [x] Instrument command/behavior receipt intervals, timing percentiles, motion continuity and unexpected stop events during the measured window.
- [x] Investigate scheduling/clock and callback freshness causes using captured data, and add focused regression tests before fixes.
- [ ] Run sustained straight, curved and stop/start workloads, with multiple runs and separate evidence for normal motion and mandated safety stops.
- [ ] Review changes, run the complete suite, update PR #1 and keep candidate tags reproducible.
- Physical robot validation is a separate follow-up: the user confirmed no robot is connected and requested software/simulation optimization first.

## Project 6 reference requested by the user

Reviewed `E:/AI-AGENT/CODEX-PROJECT/nitree/go2_gesture` and the earlier chat “继续项目6实验”. The useful integration lessons are to restart gesture holds after a frame gap, fire once per continuous hold, choose the robot-facing interface from the route rather than assuming `eth0`, and validate camera recognition before enabling motion. Retain V1's start/pause/stop/select semantics and its single safety command authority; project 6's Sit/Hello/Heart actions are not target-following commands.

- [x] Reproduce the stale-hold trigger after camera silence; port the 0.75 s frame-gap reset and retain cooldown, with pure and ROS node regression tests.
- [x] Document the reference and the staged sensor-only/gesture/command-chain checks.

## Sustained-run investigation

The first completed 60 s workloads at `a6bd230` failed (straight twice, curve once), with 0 collisions but tracking occupancy only 32% / 55.1% / 32%. Reports remain in `go2_tests/results/v1_stability`. Interrupted later repetitions are not counted as completed trials.

- The straight actor reverses instantly at 0.28 m/s, beyond the robot's 0.25 m/s reverse bound. Captured camera frames show the approaching person clipped outside the camera's vertical field. Do not hide this limit by increasing speed bounds or weakening loss-stop rules.
- A high publication threshold discarded fresh low-score measurements already associated by ByteTrack. Added a 0.35 s, overlapping raw-ID continuation gate using the existing low confidence threshold. New weak IDs, missing measurements, stale IDs and large jumps are rejected; confidence is never fabricated. The downstream behavior confidence gate remains enabled.
- In the curve diagnostic replay, actual position changes were about 0.25 m/s at times when the upstream forward command was about 0.13 m/s. Range gradually shrank from about 1.22 m toward 1.0 m. Test bounded, low-pass-filtered linear feedback in the simulation adapter; actual robot gains remain outside this change.
- Extended the real ROS regression through `sim_motion_adapter`: the old adapter failed to zero within 100 ms after an upstream pause. It now clears its smoother and compensation on zero commands, timeouts and safety stops. This is command-chain timing, not a measured physical stopping guarantee.

## User-approved detection policy refinement

On 2026-12-08 the user explicitly selected: “漏检先停车并保留锁定，200 ms 内同一目标恢复可续跟；持续丢失则解锁”. This replaces immediate unlock on the first missed frame. It does not authorize movement on old estimates, prediction, search or a different identity. The short hold is PAUSED with zero output; its deadline uses a monotonic wall clock, expires before considering a late returning observation, and operator pause/stop/estop override it. Five focused tests and the actual ROS chain exercise the policy.

Independent review constrained simulation velocity compensation to the original authorized direction AND calibrated effort, so it can suppress overspeed but cannot reverse or amplify obstacle-slowed commands. Invalid odometry disables feedback. All 14 packages and 184 checks / 177 independent tests passed before the detection-policy refinement; the complete suite will be rerun for the final revision.

## Transport and source-cadence investigation

The detection-policy revision passed the full build and 189 checks / 182 independent tests. Its 60 s curve replay still failed (46.8% tracking): camera/detection maximum gaps were 1179.696/1114.376 ms, while command maximum gap was 43.649 ms. This distinguishes upstream interruptions from a stalled command heartbeat.

An isolated 720p/20 Hz transport comparison showed a smaller maximum gap with a loopback UDP/8 MiB profile, but the full replay did not validate that change (camera gap 969.636 ms, distance error 2.072 m). Runtime defaults were preserved. An offline 640/960 resolution comparison also failed to show an overall improvement. Both experiments and their failures are retained under `go2_tests/results/v1_udp_transport/`.

Next measure odometry and target-ground-truth receipt intervals alongside images to distinguish whole-simulator pauses from image-only delivery interruptions. Sustained stability remains unproven; no new passing candidate tag is justified yet.

The next default-transport replay (`v1_clock_diagnostics`) observed maximum gaps of 1174.007 ms (camera), 884.393 ms (odometry), and 1368.666 ms (target GT), versus 48.269 ms for final commands. Interruptions affect multiple simulation/clock-dependent sources, so an image-only receiver explanation is insufficient. The next isolated experiment changes only `RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS`, preserving all watchdogs and target confirmation deadlines; its environment is recorded under `v1_async_publication`.

The asynchronous-publication replay also failed: tracking 47.4%, camera/odometry/GT maximum gaps 1228.760/927.183/1185.832 ms. It was not adopted. The option follows the [rmw_fastrtps publication-mode documentation](https://github.com/ros2/rmw_fastrtps#change-publication-mode); changing it did not establish the blocking-source hypothesis.

The actual current Gazebo renderer was confirmed in `~/.gazebo/ogre.log` as D3D12 on the RTX 4060, despite older reports describing software rendering. Next compare a controlled llvmpipe renderer with four rendering threads to test whether sharing the GPU between WSLg rendering and CUDA contributes to the stalls. This experiment retains the 720p camera, CHAMP physics, trajectory, model, deadlines and gates.

The software-rendering replay also failed (tracking 71.4%, camera maximum gap 1192.323 ms, camera 7.89 Hz). Neither renderer nor transport configuration has established a solution. Next capture Gazebo send-call durations and process CPU/wait-state samples, correlated with timestamped source gaps; profiling overhead means that replay is diagnostic, not passing acceptance evidence.

A focused ROS regression then reproduced an unobserved short E-stop pulse: the safety node already forced publication on both service edges, so periodic-publication delay was not assumed to be the cause. Added persistent `SafetyStatus.estop_generation`: an engage increments it and release keeps it visible, allowing behavior to disarm even when only a later released status is observed. Same-generation updates do not prevent a subsequent manual restart; a generation reset also disarms after an observed producer restart. The interface was fully rebuilt. Final results after correcting the new producer test's status-throttle setup: 192 colcon checks, 0 failures/errors/skips; 60 focused safety/behavior/QA cases also passed. Read-only independent review found no blocking issue and confirmed all nodes must rebuild/restart for the new message definition.

## Gazebo pacing clock

The seccomp-filtered trace located two odometry gaps (855.627/862.989 ms) containing UTC clock corrections of −835.053/−789.276 ms relative to monotonic time. Gazebo CPU utilization dropped during the gaps; all traced sends completed within 6.57 ms. Raw clock/CPU samples, the compressed send trace and summary are retained in `v1_runtime_profile_bpf`; the first unfiltered trace in `v1_runtime_profile` timed out during startup and is diagnostic only.

Installed Gazebo 11.10.2 code and upstream `World::Step` confirm realtime-based sleep calculations. A deterministic process-only clock-injection test failed against the original library, then passed with a Gazebo-specific `GetWallTime`/`SetToWallTime` override. The library anchors the initial Unix epoch to monotonic elapsed time, is preloaded only into scoped gzserver launch actions, and leaves libc clocks, ROS timestamps, system time and watchdog deadlines alone. Independent review found a default-constructor shared-write side effect; the thread-local Time now uses its two-argument constructor instead.

The first 60 s curve run with this clock change had odometry maximum gap 64.988 ms (no gaps over 100 ms), GT maximum gap 135.855 ms and control 49.99 Hz. Camera maximum gap decreased to 414.757 ms. It still failed tracking at 47.5% after a detection-loss unlock; distance error was 0.176 m, collisions 0. Do not claim sustained tracking is fixed. Next retain detection/image evidence at the loss transition to identify the remaining visual failure.

## Short-gap measurement association

The image observer replay (`v1_visual_loss_probe`, diagnostic only) reached 86.0% tracking but still failed. Captured events show about 380 ms without a target while it remained visible. Native and simple ByteTrack regression tests reproduced strong measurement -> empty frame -> same-class overlapping score-0.30 measurement being discarded despite arriving within 200 ms. V1 now explicitly enables bounded fresh-measurement reassociation, keeping original confidence, same class, last-measurement IoU >=0.50 and native predicted-IoU assignment; empty frames never emit predicted detections.

Replacing native ByteTrack with the simplified implementation was rejected after a 60 s experiment regressed to 7.4% tracking (`v1_short_gap_reassociation`). The final PyTorch path keeps native ByteTrack. Its first 60 s wrapper experiment reached 79.9%, error 0.132 m, zero collisions, but still unlocked after a longer loss and did not pass. These results precede a further conservative review correction: promotion requires exactly one weak candidate and exactly one qualifying lost ID. Two ambiguous same-class counterexamples failed before that correction and pass afterward. V2 defaults retain zero short-gap grace and the existing native tracker path. Full build/test after the correction: 14 packages built; 208 colcon checks /199 independent tests, zero failures/errors/skips.

Offline comparison of the 250 saved JPEG frames found 30 with original confidence <0.25. Adding a 10% constant border produced >=0.35 detections in 19 of those, versus 9 with horizontal flip and 11 with a crop. JPEG compression and biased sampling limit this evidence. Next test a default-off current-frame padded redetection path; preserve real boxes/scores, unique recent-ID association and all existing stopping/deadline gates. The written experiment design is `docs/superpowers/specs/2026-12-08-v1-current-frame-redetection.md`.

## Default-off padded redetection experiment and Chinese handoff

Implemented the opt-in current-frame second pass. A single recent native ID, current same-class detection >=the publication score, IoU >=0.50 and unique candidate are required; mapped boxes are clipped to the original image and keep their real scores. Native new-track creation is disabled for a frame accepting a secondary measurement, with threshold restoration in `finally`. Missing frames remain empty and behavior deadlines are unchanged. Unit tests cover coordinates, ambiguity, invalid/out-of-image boxes, no history, stale history and no new IDs; a real GPU regression recovers the captured weak frame under the same native ID and still emits nothing for a black frame. Independent read-only review found no important issue.

The first 60 s experiment (`v1_padded_redetection`) reached tracking 92.2%, valid distance coverage 98.6%, distance error 0.142 m, 0 collisions, P2C P95 69.5 ms and control 50.00 Hz. It still failed due to about 4.1 s of stopped motion after a late loss. A clock-fixed loopback UDP/8 MiB comparison (`v1_padding_udp_clock_fixed`) reached 74.1% and also failed; that transport profile was not adopted. Padded redetection remains off by default. Next inspect Gazebo's native `/gazebo/performance_metrics` to distinguish renderer output from ROS image delivery before another runtime-default change.

The user added detailed Chinese README and final GitHub-branch delivery to the active goal. README has been rewritten with V1 rules, dependencies, build paths, launches, module-by-module checks, test commands, real-hardware interlocks, current failed acceptance evidence and version management. Documentation must be updated with final verification, not describe the still-failing long runs as stable.

Final full verification for this default-off experiment revision: 14 packages built, 222 colcon checks /213 independent tests passed with zero errors/failures/skips. This unit result does not change either long-run FAIL result.

## Native camera and locomotion-layer diagnosis

Native `/gazebo/performance_metrics` from a further failed quadruped replay (`v1_native_camera_profile`, 91.7% tracked) contained 107 complete camera samples: renderer FPS averaged 18.55, instantaneous sensor update rate averaged 19.91 Hz, while whole-window ROS detection receipt was 11.45 Hz. Sampling began partway through the run; these rates alone do not locate every lost frame. Gazebo's metric semantics are documented at https://classic.gazebosim.org/tutorials?tut=performance_metrics .

A best-effort/keep_last(1) camera publisher experiment was tested and then rolled back, with the exact patch and observed QoS retained under `v1_camera_best_effort`. Reliability was observed as BEST_EFFORT; Fast DDS discovery reported history/depth UNKNOWN, so the initial combined depth check was not a valid runtime observability check. Other tracking and motion criteria also failed (88.9% tracked); no report was changed to PASS. The active camera defaults remain unchanged.

Next isolated the existing kinematic plant without changing control/perception/safety gates. The first run reached 99.9% tracked and zero command interruptions but failed because the monitor still listened to the quadruped `/cmd_vel/smooth` output. Added optional backend topic selection (quadruped default unchanged), exposed `--sim-mode` in the V1 runner, and recorded mode/topic in the report. The fresh 60 s curve replay `v1_kinematic_backend_observed` passed every gate: tracking 99.9%, distance error 0.154 m, valid range coverage 99.8%, P2C P95 58.57 ms, command/backend P95 24.46/24.40 ms and max gaps 46.33/44.24 ms, zero motion interruptions and collisions. Focused QA regression: 19 passed. This is a kinematic-layer PASS only; quadruped physical stability remains unresolved. Next correlate body roll/pitch, detections and actuator stop transitions in the quadruped plant.
