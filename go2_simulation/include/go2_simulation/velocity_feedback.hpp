#pragma once

#include <algorithm>
#include <cmath>

namespace go2_simulation {

struct VelocityFeedbackConfig {
  double feedforward_gain{1.08};
  double output_limit{0.48};
  double kp{0.50};
  double ki{1.0};
  double trim_limit{0.18};
  double trim_rate_limit{0.60};
  double filter_tau_sec{0.40};
};

class VelocityFeedback {
 public:
  explicit VelocityFeedback(VelocityFeedbackConfig config = {}) : cfg_(config) {}
  void reset() { filtered_ = integral_ = correction_ = 0.0; initialized_ = false; }
  double step(double desired, double measured, double dt, bool feedback_enabled) {
    if (!std::isfinite(desired)) desired = 0.0;
    const double feedforward = desired * cfg_.feedforward_gain;
    // This adapter runs AFTER safety arbitration. Feedback may reduce motion,
    // but cannot request an axis direction whose obstacle sector was not checked.
    // Do not amplify an obstacle slowdown either: the existing calibrated
    // feedforward is the full effort authorized for this safe command.
    const double authorized = std::clamp(feedforward, -cfg_.output_limit, cfg_.output_limit);
    const double lower = std::min(0.0, authorized);
    const double upper = std::max(0.0, authorized);
    if (!feedback_enabled || desired == 0.0 || !std::isfinite(measured)
        || !std::isfinite(dt) || dt <= 0.0 || dt > 0.25) {
      reset();
      return std::clamp(feedforward, lower, upper);
    }
    if (!initialized_) {
      filtered_ = measured;
      initialized_ = true;
    }
    const double alpha = dt / (std::max(0.05, cfg_.filter_tau_sec) + dt);
    filtered_ += alpha * (measured - filtered_);
    const double error = desired - filtered_;
    const double next_integral = std::clamp(integral_ + cfg_.ki * error * dt,
                                          -cfg_.trim_limit, cfg_.trim_limit);
    const double raw_trim = cfg_.kp * error + next_integral;
    const double raw_output = feedforward + raw_trim;
    const bool saturated_in_error_direction =
        (raw_output >= upper && error > 0.0) || (raw_output <= lower && error < 0.0);
    if ((std::abs(raw_trim) < cfg_.trim_limit || raw_trim * error < 0.0)
        && !saturated_in_error_direction) {
      integral_ = next_integral;
    }
    const double trim = std::clamp(cfg_.kp * error + integral_, -cfg_.trim_limit, cfg_.trim_limit);
    const double max_change = cfg_.trim_rate_limit * dt;
    correction_ += std::clamp(trim - correction_, -max_change, max_change);
    return std::clamp(feedforward + correction_, lower, upper);
  }
 private:
  VelocityFeedbackConfig cfg_;
  double filtered_{0.0}, integral_{0.0}, correction_{0.0};
  bool initialized_{false};
};

}  // namespace go2_simulation
