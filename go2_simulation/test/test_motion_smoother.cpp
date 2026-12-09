#include <cmath>
#include <gtest/gtest.h>

#include "go2_simulation/motion_smoother.hpp"
#include "go2_simulation/velocity_feedback.hpp"

TEST(MotionSmootherTest, FollowsFeasibleShapedRampWithoutFilteringItAgain) {
  go2_simulation::MotionSmootherConfig config;
  config.follow_shaped_input = true;
  go2_simulation::MotionSmoother smoother(config);
  const double dt = .02;
  double velocity = 0.0, acceleration = 0.0;
  // Exact trapezoidal samples of a bounded S-curve, including its first
  // sub-deadband samples and the jerk-limited transition to constant speed.
  for (int sample = 1; sample <= 20; ++sample) {
    const double next_accel = .12 * std::max(0, std::min(sample, 12 - sample));
    velocity += .5 * (acceleration + next_accel) * dt;
    acceleration = next_accel;
    const auto out = smoother.step({velocity, 0.0, 0.0}, dt, false);
    EXPECT_NEAR(out.output_cmd.vx, velocity, 1e-9) << "sample=" << sample;
  }
}

TEST(MotionSmootherTest, ShapedInputStillLimitsUnshapedStepsAndClearsOnReset) {
  go2_simulation::MotionSmootherConfig config;
  config.follow_shaped_input = true;
  go2_simulation::MotionSmoother smoother(config);
  const double dt = .02;
  double old_v = 0.0, old_accel = 0.0;
  for (int i = 0; i < 15; ++i) {
    const auto out = smoother.step({.30, 0.0, 0.0}, dt, false);
    const double accel = (out.output_cmd.vx - old_v) / dt;
    EXPECT_LE(std::abs(accel), config.vx_axis.max_accel + 1e-9);
    EXPECT_LE(std::abs(accel - old_accel) / dt, config.vx_axis.max_jerk + 1e-9);
    EXPECT_LE(std::abs(out.output_cmd.vx), config.vx_max);
    old_v = out.output_cmd.vx;
    old_accel = accel;
  }
  smoother.reset();
  for (int i = 0; i < 10; ++i) {
    const auto out = smoother.step({}, dt, false);
    EXPECT_DOUBLE_EQ(out.output_cmd.vx, 0.0);
    EXPECT_DOUBLE_EQ(out.output_cmd.vy, 0.0);
    EXPECT_DOUBLE_EQ(out.output_cmd.wz, 0.0);
  }
}

TEST(MotionSmootherTest, SmallReceiptJitterDoesNotReintroduceASecondFilter) {
  go2_simulation::MotionSmootherConfig config;
  config.follow_shaped_input = true;
  go2_simulation::MotionSmoother smoother(config);
  double velocity = 0.0, acceleration = 0.0, previous_output = 0.0, previous_accel = 0.0;
  double output = 0.0;
  for (int sample = 1; sample <= 60; ++sample) {
    const double next_accel = .12 * std::max(0, std::min(sample, 12 - sample));
    velocity += .5 * (acceleration + next_accel) * .02;
    acceleration = next_accel;
    const double receipt_dt = sample % 2 ? .0195 : .0205;
    const auto out = smoother.step({velocity, 0.0, 0.0}, receipt_dt, false);
    // The startup ramp should propagate without another filter's delay.
    // During braking, enforce the physical limits and settling instead of
    // demanding an infeasible exact copy of jittered reference samples.
    if (sample <= 6) EXPECT_NEAR(out.output_cmd.vx, velocity, .001) << "sample=" << sample;
    output = out.output_cmd.vx;
    const double actual_accel = (output - previous_output) / receipt_dt;
    EXPECT_LE(std::abs(actual_accel), config.vx_axis.max_decel + 1e-9);
    EXPECT_LE(std::abs(actual_accel - previous_accel) / receipt_dt,
              config.vx_axis.max_jerk + 1e-8);
    previous_output = output;
    previous_accel = actual_accel;
  }
  EXPECT_NEAR(output, velocity, 1e-6);
}

TEST(MotionSmootherTest, ShapedFollowerKeepsJerkBoundAcrossWideReversals) {
  go2_simulation::MotionSmootherConfig config;
  config.follow_shaped_input = true;
  go2_simulation::MotionSmoother smoother(config);
  double previous = 0.0, previous_accel = 0.0;
  for (double target : {.42, -.25, .30, -.20, .01}) {
    for (int sample = 0; sample < 250; ++sample) {
      const double dt = sample % 2 ? .0195 : .0205;
      const auto out = smoother.step({target, 0.0, 0.0}, dt, false);
      const double accel = (out.output_cmd.vx - previous) / dt;
      EXPECT_LE(std::abs(accel), config.vx_axis.max_decel + 1e-8);
      EXPECT_LE(std::abs(accel - previous_accel) / dt, config.vx_axis.max_jerk + 1e-8);
      EXPECT_LE(out.output_cmd.vx, config.vx_max);
      EXPECT_GE(out.output_cmd.vx, config.vx_min);
      previous = out.output_cmd.vx;
      previous_accel = accel;
    }
    EXPECT_NEAR(previous, target, 1e-5);
  }
}

TEST(MotionSmootherTest, LowSpeedRampAccumulatesAndSettlesWithoutJerkSpikes) {
  go2_simulation::MotionSmootherConfig config;
  go2_simulation::MotionSmoother smoother(config);
  double previous_velocity = 0.0;
  double previous_acceleration = 0.0;
  double maximum_jerk = 0.0;
  for (const double target : {0.01, 0.03, 0.1, 0.0, -0.03, -0.1, 0.0}) {
    for (int i = 0; i < 150; ++i) {
      auto result = smoother.step({target, 0.0, 0.0}, 0.02, false);
      if (i == 0 && previous_velocity == 0.0 && target != 0.0) {
        EXPECT_GT(result.output_cmd.vx * target, 0.0);
      }
      double acceleration = (result.output_cmd.vx - previous_velocity) / 0.02;
      maximum_jerk = std::max(maximum_jerk,
                            std::abs(acceleration - previous_acceleration) / 0.02);
      previous_velocity = result.output_cmd.vx;
      previous_acceleration = acceleration;
    }
    EXPECT_NEAR(previous_velocity, target, 1e-4);
  }
  EXPECT_LE(maximum_jerk, config.vx_axis.max_jerk + 1e-6);
}

TEST(VelocityFeedbackTest, ReducesGaitOverspeedWithinAuthorizedEffort) {
  go2_simulation::VelocityFeedback feedback;
  double actual = 0.08;
  for (double desired : {0.20, -0.15, 0.12}) {
    for (int sample = 0; sample < 400; ++sample) {
      const double command = feedback.step(desired, actual, 0.02, true);
      const double gait_bias = std::copysign(0.08, desired);
      actual += (command + gait_bias - actual) * (0.02 / 0.15);
      ASSERT_LE(std::abs(command), 0.48);
      ASSERT_LE(std::abs(command), std::abs(desired) * 1.08 + 1e-9);
      ASSERT_GE(command * desired, 0.0);
    }
    EXPECT_NEAR(actual, desired, 0.01);
  }
}

TEST(VelocityFeedbackTest, BoundsCorrectionChangesAndClearsTrimAtStop) {
  go2_simulation::VelocityFeedback feedback;
  double previous = 0.108;
  for (int sample = 0; sample < 100; ++sample) {
    const double command = feedback.step(0.10, 0.40, 0.02, true);
    EXPECT_GE(command, 0.0) << "Feedback must not authorize reverse motion after forward safety arbitration";
    EXPECT_LE(std::abs(command - previous), 0.60 * 0.02 + 1e-9);
    previous = command;
  }
  EXPECT_DOUBLE_EQ(feedback.step(0.0, 0.40, 0.02, false), 0.0);
  const double resumed = feedback.step(0.10, 0.10, 0.02, true);
  EXPECT_NEAR(resumed, 0.108, 1e-6);
}
