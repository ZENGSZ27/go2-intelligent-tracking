#include <cmath>
#include <gtest/gtest.h>

#include "go2_simulation/motion_smoother.hpp"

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
