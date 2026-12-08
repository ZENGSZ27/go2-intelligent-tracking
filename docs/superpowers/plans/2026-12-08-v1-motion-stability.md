# V1 Motion Stability Plan

**Goal:** Continue improving V1 until sustained target following is stable and motion is smooth, with measured timing and velocity continuity rather than only average FPS or tracking occupancy.

**Baseline:** `v1.0.0-rc.1` / `4447785`, existing `fix/v1-acceptance` worktree and PR #1. Preserve stop-on-loss, hardware TX lock, watchdog thresholds and immediate safety stops. Physical motion remains unverified until a robot is available and the corresponding preflight can be performed.

## Reproduced evidence

- Pure C++ replay: a constant 0.01 m/s target produces zero output for all 250 steps. Output deadband resets the integrated velocity each step.
- At 0.10 m/s, the first nonzero output jumps to 0.006 m/s and produces 15 m/s^3 sampled jerk despite the configured 6 m/s^3 limit.
- Existing Gazebo logs contain BEHAVIOR_TIMEOUT/NO_TARGET transitions during otherwise successful V1 tracking. Average frequency and tracking-state occupancy do not measure these command interruptions.

## Work

- [ ] Add failing low-speed and sampled-output continuity tests; correct the smoother at the reproduced source, then verify regular and safety-stop tests.
- [ ] Instrument command/behavior receipt intervals, timing percentiles, motion continuity and unexpected stop events during the measured window.
- [ ] Investigate scheduling/clock and callback freshness causes using captured data, and add focused regression tests before fixes.
- [ ] Run sustained straight, curved and stop/start workloads, with multiple runs and separate evidence for normal motion and mandated safety stops.
- [ ] Review changes, run the complete suite, update PR #1 and keep candidate tags reproducible.
- [ ] Validate actual robot motion when hardware and authorization are available; do not infer it from simulated command smoothness.
