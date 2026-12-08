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
- [ ] Document the reference and the staged sensor-only/gesture/command-chain checks.
