#include <cmath>
#include <gtest/gtest.h>

#include "go2_simulation/motion_smoother.hpp"
#include "go2_simulation/velocity_feedback.hpp"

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

TEST(VelocityFeedbackTest, RejectsSteadyGaitVelocityBiasInBothDirections) {
  go2_simulation::VelocityFeedback feedback;
  double actual = 0.08;
  for (double desired : {0.20, -0.15, 0.05}) {
    for (int sample = 0; sample < 400; ++sample) {
      const double command = feedback.step(desired, actual, 0.02, true);
      actual += (command + 0.08 - actual) * (0.02 / 0.15);
      ASSERT_LE(std::abs(command), 0.48);
    }
    EXPECT_NEAR(actual, desired, 0.01);
  }
}

TEST(VelocityFeedbackTest, BoundsCorrectionChangesAndClearsTrimAtStop) {
  go2_simulation::VelocityFeedback feedback;
  double previous = 0.108;
  for (int sample = 0; sample < 100; ++sample) {
    const double command = feedback.step(0.10, 0.40, 0.02, true);
    EXPECT_LE(std::abs(command - previous), 0.60 * 0.02 + 1e-9);
    previous = command;
  }
  EXPECT_DOUBLE_EQ(feedback.step(0.0, 0.40, 0.02, false), 0.0);
  const double resumed = feedback.step(0.10, 0.10, 0.02, true);
  EXPECT_NEAR(resumed, 0.108, 1e-6);
}
