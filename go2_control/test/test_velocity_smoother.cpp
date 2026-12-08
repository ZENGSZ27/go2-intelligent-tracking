#include <gtest/gtest.h>
#include <cmath>
#include <limits>

#include "go2_control/velocity_smoother.hpp"

namespace bs = go2_control::behavior_state;

using go2_control::SmootherSourceInput;
using go2_control::SmootherStepResult;
using go2_control::Twist2D;
using go2_control::VelocitySmoother;
using go2_control::VelocitySmootherConfig;
using go2_control::arbitrateSmootherInput;

namespace {

VelocitySmootherConfig makeSmootherConfig() {
  VelocitySmootherConfig cfg;
  cfg.deadband_eps = 0.005;
  cfg.vx_min = -0.25;
  cfg.vx_max = 0.42;
  cfg.vy_max = 0.20;
  cfg.wz_max = 0.75;
  cfg.rot_coupling_weight = 0.35;
  cfg.turn_arc_min_linear_ratio = 0.35;
  cfg.turn_arc_gain = 1.2;
  cfg.turn_arc_floor_vx = 0.05;
  cfg.vx_axis = {1.10, 1.60, 6.00};
  cfg.vy_axis = {0.80, 1.20, 4.50};
  cfg.wz_axis = {1.80, 2.40, 10.00};
  cfg.accel_gain = 9.0;
  cfg.feedforward_gain = 0.75;
  cfg.velocity_snap_eps = 0.003;
  cfg.accel_snap_eps = 0.05;
  return cfg;
}

}  // namespace

TEST(VelocitySmootherTest, EllipticEnvelopeClampsAndSanitizes) {
  VelocitySmoother smoother(makeSmootherConfig());

  double scale = 0.0;
  auto fwd = smoother.clampElliptic(Twist2D{0.42, 0.0, 0.0}, &scale);
  EXPECT_NEAR(fwd.vx, 0.42, 1e-6);
  EXPECT_NEAR(scale, 1.0, 1e-6);

  // Coupled overshoot respects elliptic envelope and sanitizes NaN/Inf
  auto coupled = smoother.clampElliptic(
      Twist2D{1.0, std::numeric_limits<double>::quiet_NaN(), 0.75}, &scale);
  EXPECT_DOUBLE_EQ(coupled.vy, 0.0);
  EXPECT_LT(scale, 1.0);
  const double nx = coupled.vx / 0.42;
  const double ny = coupled.vy / 0.20;
  const double nz = coupled.wz / 0.75;
  EXPECT_LE(nx * nx + ny * ny + 0.35 * nz * nz, 1.0 + 1e-6);

  auto back = smoother.clampElliptic(Twist2D{-1.2, 0.0, 0.0}, &scale);
  EXPECT_NEAR(back.vx, -0.25, 1e-6);
}

TEST(VelocitySmootherTest, TurnArcBlendingPreservesForwardProgress) {
  VelocitySmoother smoother(makeSmootherConfig());

  auto arc = smoother.applyTurnArcBlending(Twist2D{0.40, 0.0, 0.75});
  EXPECT_GE(arc.vx, 0.05);
  EXPECT_LT(arc.vx, 0.40);

  auto spin = smoother.applyTurnArcBlending(Twist2D{0.0, 0.0, 0.60});
  EXPECT_DOUBLE_EQ(spin.vx, 0.0);
  EXPECT_DOUBLE_EQ(spin.wz, 0.60);
}

TEST(VelocitySmootherTest, SCurveAccelDecelAndJerkClamping) {
  const auto cfg = makeSmootherConfig();
  VelocitySmoother smoother(cfg);
  const double dt = 0.02;  // 50 Hz

  double prev_a = 0.0;
  SmootherStepResult res;
  for (int i = 0; i < 60; ++i) {
    res = smoother.step(Twist2D{0.42, 0.0, 0.0}, dt, false);
    const double da = std::abs(res.output_accel.vx - prev_a);
    EXPECT_LE(da, cfg.vx_axis.max_jerk * dt + 1e-5);
    EXPECT_LE(res.output_accel.vx, cfg.vx_axis.max_accel + 1e-5);
    EXPECT_GE(res.output_accel.vx, -cfg.vx_axis.max_decel - 1e-5);
    prev_a = res.output_accel.vx;
  }
  EXPECT_NEAR(res.output_cmd.vx, 0.42, 0.005);

  // Decelerate smoothly to zero within max_decel & max_jerk
  for (int i = 0; i < 50; ++i) {
    res = smoother.step(Twist2D{0.0, 0.0, 0.0}, dt, true);
    const double da = std::abs(res.output_accel.vx - prev_a);
    EXPECT_LE(da, cfg.vx_axis.max_jerk * dt + 1e-5);
    EXPECT_GE(res.output_accel.vx, -cfg.vx_axis.max_decel - 1e-5);
    prev_a = res.output_accel.vx;
  }
  EXPECT_NEAR(res.output_cmd.vx, 0.0, 1e-3);
}

TEST(VelocitySmootherTest, WatchdogTimeoutBypassAndBehaviorArbitration) {
  SmootherSourceInput src;
  src.has_behavior = true;
  src.behavior_age_sec = 0.02;
  src.behavior_state = bs::STATE_TRACKING;
  src.require_behavior_state = true;
  src.behavior_timeout_sec = 0.60;
  src.cmd_timeout_sec = 0.20;

  // Tracking command alone is blocked when allow_direct_tracking_bypass == false
  src.has_tracking = true;
  src.tracking_age_sec = 0.02;
  src.tracking_cmd = Twist2D{0.30, 0.0, 0.20};
  src.allow_direct_tracking_bypass = false;
  auto dec = arbitrateSmootherInput(src);
  EXPECT_TRUE(dec.force_zero_target);
  EXPECT_TRUE(dec.timed_out);

  // Enabling allow_direct_tracking_bypass permits fallback to /tracking/cmd_vel
  src.allow_direct_tracking_bypass = true;
  dec = arbitrateSmootherInput(src);
  EXPECT_FALSE(dec.force_zero_target);
  EXPECT_EQ(dec.active_source, "DIRECT_TRACKING_BYPASS");
  EXPECT_DOUBLE_EQ(dec.raw_target.vx, 0.30);

  // Fresh /planning/cmd_vel takes priority over direct tracking bypass
  src.has_planning = true;
  src.planning_age_sec = 0.02;
  src.planning_cmd = Twist2D{0.20, 0.10, -0.15};
  dec = arbitrateSmootherInput(src);
  EXPECT_FALSE(dec.force_zero_target);
  EXPECT_EQ(dec.active_source, "PLANNING");
  EXPECT_DOUBLE_EQ(dec.raw_target.vx, 0.20);
  EXPECT_DOUBLE_EQ(dec.raw_target.vy, 0.10);

  // Watchdog expiration (> 200 ms) forces zero target
  src.planning_age_sec = 0.25;
  src.tracking_age_sec = 0.25;
  dec = arbitrateSmootherInput(src);
  EXPECT_TRUE(dec.force_zero_target);
  EXPECT_TRUE(dec.timed_out);
  EXPECT_EQ(dec.reason, "CMD_WATCHDOG_TIMEOUT");

  // ESTOP forces immediate hard zero even with fresh planning command
  src.planning_age_sec = 0.01;
  src.behavior_state = bs::STATE_ESTOP;
  dec = arbitrateSmootherInput(src);
  EXPECT_TRUE(dec.force_zero_target);
  EXPECT_TRUE(dec.hard_zero_immediate);
  EXPECT_EQ(dec.reason, "BEHAVIOR_ESTOP");
}

TEST(VelocitySmootherTest, LowSpeedCommandsDoNotStickAtZeroDuringRamp) {
  for (const double target : {0.01, -0.01, 0.03, -0.03}) {
    VelocitySmoother smoother(makeSmootherConfig());
    const auto first = smoother.step(Twist2D{target, 0.0, 0.0}, 0.02, false);
    EXPECT_GT(first.output_cmd.vx * target, 0.0) << "target=" << target;
    for (int i = 0; i < 250; ++i) {
      smoother.step(Twist2D{target, 0.0, 0.0}, 0.02, false);
    }
    EXPECT_NEAR(smoother.currentVelocity().vx, target, 1e-4);
  }
}

TEST(VelocitySmootherTest, ActualOutputRampRespectsSampledJerkLimit) {
  const auto cfg = makeSmootherConfig();
  VelocitySmoother smoother(cfg);
  double previous_velocity = 0.0;
  double previous_acceleration = 0.0;
  for (int i = 0; i < 10; ++i) {
    const auto result = smoother.step(Twist2D{0.1, 0.0, 0.0}, 0.02, false);
    const double acceleration = (result.output_cmd.vx - previous_velocity) / 0.02;
    const double jerk = (acceleration - previous_acceleration) / 0.02;
    EXPECT_LE(std::abs(jerk), cfg.vx_axis.max_jerk + 1e-6) << "step=" << i;
    previous_velocity = result.output_cmd.vx;
    previous_acceleration = acceleration;
  }
}

TEST(VelocitySmootherTest, SampledVelocityRemainsSmoothThroughSettlingAndReversals) {
  const auto cfg = makeSmootherConfig();
  VelocitySmoother smoother(cfg);
  double previous_velocity = 0.0;
  double previous_acceleration = 0.0;
  double maximum_jerk = 0.0;
  for (const double target : {0.01, 0.03, 0.1, 0.03, 0.0, -0.03, -0.1, 0.0}) {
    for (int i = 0; i < 150; ++i) {
      const auto result = smoother.step(Twist2D{target, 0.0, 0.0}, 0.02, false);
      const double acceleration = (result.output_cmd.vx - previous_velocity) / 0.02;
      maximum_jerk = std::max(maximum_jerk,
                            std::abs(acceleration - previous_acceleration) / 0.02);
      previous_velocity = result.output_cmd.vx;
      previous_acceleration = acceleration;
    }
    EXPECT_NEAR(previous_velocity, target, 1e-4);
  }
  EXPECT_LE(maximum_jerk, cfg.vx_axis.max_jerk + 1e-6);
}

TEST(VelocitySmootherTest, OperatorStopsAndUpstreamTimeoutsImmediatelyResetMotion) {
  for (const auto state : {bs::STATE_IDLE, bs::STATE_PAUSED, bs::STATE_ESTOP,
                           bs::STATE_FAULT}) {
    SmootherSourceInput src;
    src.has_behavior = true;
    src.behavior_age_sec = 0.01;
    src.behavior_state = state;
    src.has_planning = true;
    src.planning_age_sec = 0.01;
    src.planning_cmd = Twist2D{0.3, 0.1, 0.4};
    const auto decision = arbitrateSmootherInput(src);
    EXPECT_TRUE(decision.hard_zero_immediate) << "state=" << state;
  }

  SmootherSourceInput src;
  src.has_behavior = true;
  src.behavior_age_sec = 0.7;
  src.behavior_state = bs::STATE_TRACKING;
  EXPECT_TRUE(arbitrateSmootherInput(src).hard_zero_immediate);
  src.has_behavior = false;
  EXPECT_TRUE(arbitrateSmootherInput(src).hard_zero_immediate);
  src.has_behavior = true;
  src.behavior_age_sec = 0.01;
  EXPECT_TRUE(arbitrateSmootherInput(src).hard_zero_immediate);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
