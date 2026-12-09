#pragma once

#include <algorithm>
#include <cmath>

namespace go2_simulation {

struct AxisConfig {
  double max_accel{0.0};
  double max_decel{0.0};
  double max_jerk{0.0};
};

struct MotionSmootherConfig {
  bool follow_shaped_input{false};
  double deadband_eps{0.005};
  double vx_min{-0.25};
  double vx_max{0.42};
  double vy_max{0.20};
  double wz_max{0.75};
  double rot_coupling_weight{0.35};

  double turn_arc_min_linear_ratio{0.35};
  double turn_arc_gain{1.2};
  double turn_arc_floor_vx{0.05};

  AxisConfig vx_axis{1.10, 1.60, 6.00};
  AxisConfig vy_axis{0.80, 1.20, 4.50};
  AxisConfig wz_axis{1.80, 2.40, 10.00};

  double accel_gain{9.0};
  double feedforward_gain{0.75};
  double velocity_snap_eps{0.003};
  double accel_snap_eps{0.05};
};

struct Twist2D {
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct AxisState {
  double v{0.0};
  double a{0.0};
  double prev_ref{0.0};
  bool has_prev_ref{false};
};

struct SmootherStepResult {
  Twist2D clamped_target;
  Twist2D output_cmd;
  Twist2D output_accel;
  Twist2D output_jerk;
  double envelope_scale{1.0};
};

/**
 * @brief Continuous 50 Hz jerk-limited S-curve smoother for Go2 simulation actuation.
 */
class MotionSmoother {
 public:
  explicit MotionSmoother(const MotionSmootherConfig& cfg) : cfg_(cfg) {}

  void setConfig(const MotionSmootherConfig& cfg) { cfg_ = cfg; }
  const MotionSmootherConfig& config() const { return cfg_; }

  void reset() {
    state_x_ = AxisState{};
    state_y_ = AxisState{};
    state_z_ = AxisState{};
  }

  static double sanitize(double val) {
    return std::isfinite(val) ? val : 0.0;
  }

  Twist2D clampElliptic(const Twist2D& raw, double* out_scale = nullptr,
                       bool apply_deadband = true) const {
    double vx = std::clamp(sanitize(raw.vx), cfg_.vx_min, cfg_.vx_max);
    double vy = std::clamp(sanitize(raw.vy), -cfg_.vy_max, cfg_.vy_max);
    double wz = std::clamp(sanitize(raw.wz), -cfg_.wz_max, cfg_.wz_max);

    if (apply_deadband) {
      if (std::abs(vx) < cfg_.deadband_eps) vx = 0.0;
      if (std::abs(vy) < cfg_.deadband_eps) vy = 0.0;
      if (std::abs(wz) < cfg_.deadband_eps) wz = 0.0;
    }

    const double vx_denom = (vx >= 0.0) ? std::max(1e-6, cfg_.vx_max)
                                        : std::max(1e-6, std::abs(cfg_.vx_min));
    const double vy_denom = std::max(1e-6, cfg_.vy_max);
    const double wz_denom = std::max(1e-6, cfg_.wz_max);

    const double nx = vx / vx_denom;
    const double ny = vy / vy_denom;
    const double nz = wz / wz_denom;

    const double r2 = nx * nx + ny * ny + cfg_.rot_coupling_weight * nz * nz;
    double scale = 1.0;
    if (r2 > 1.0) {
      scale = 1.0 / std::sqrt(r2);
      vx *= scale;
      vy *= scale;
      wz *= scale;
    }
    if (out_scale) {
      *out_scale = scale;
    }
    return Twist2D{vx, vy, wz};
  }

  Twist2D applyTurnArcBlending(const Twist2D& cmd) const {
    Twist2D out = cmd;
    if (std::abs(cmd.vx) > cfg_.deadband_eps &&
        std::abs(cmd.wz) > cfg_.deadband_eps &&
        cfg_.wz_max > 1e-6) {
      const double wz_norm = std::min(1.0, std::abs(cmd.wz) / cfg_.wz_max);
      const double ratio =
          cfg_.turn_arc_min_linear_ratio +
          (1.0 - cfg_.turn_arc_min_linear_ratio) *
              std::exp(-cfg_.turn_arc_gain * wz_norm * wz_norm);
      double blended_vx = cmd.vx * ratio;
      const double min_floor =
          std::min(std::abs(cmd.vx), cfg_.turn_arc_floor_vx);
      if (std::abs(blended_vx) < min_floor) {
        blended_vx = std::copysign(min_floor, cmd.vx);
      }
      out.vx = blended_vx;
    }
    return out;
  }

  SmootherStepResult step(const Twist2D& raw_target, double dt, bool timed_out) {
    SmootherStepResult result;
    const Twist2D effective_raw = timed_out ? Twist2D{0.0, 0.0, 0.0} : raw_target;

    double env_scale = 1.0;
    // A safety-filtered upstream ramp already contains deadband and turn-arc
    // shaping. Preserve its small first samples, but always keep the envelope.
    const Twist2D clamped = clampElliptic(effective_raw, &env_scale, !cfg_.follow_shaped_input);
    const Twist2D blended = cfg_.follow_shaped_input ? clamped : applyTurnArcBlending(clamped);

    result.clamped_target = blended;
    result.envelope_scale = env_scale;

    if (dt <= 0.0 || !std::isfinite(dt)) {
      result.output_cmd = Twist2D{state_x_.v, state_y_.v, state_z_.v};
      result.output_accel = Twist2D{state_x_.a, state_y_.a, state_z_.a};
      return result;
    }

    const double prev_ax = state_x_.a;
    const double prev_ay = state_y_.a;
    const double prev_az = state_z_.a;

    stepAxis(blended.vx, dt, cfg_.vx_axis, state_x_);
    stepAxis(blended.vy, dt, cfg_.vy_axis, state_y_);
    stepAxis(blended.wz, dt, cfg_.wz_axis, state_z_);

    Twist2D out_cmd{state_x_.v, state_y_.v, state_z_.v};
    out_cmd = clampElliptic(out_cmd, nullptr, false);
    state_x_.v = out_cmd.vx;
    state_y_.v = out_cmd.vy;
    state_z_.v = out_cmd.wz;

    result.output_cmd = out_cmd;
    result.output_accel = Twist2D{state_x_.a, state_y_.a, state_z_.a};
    result.output_jerk = Twist2D{
        (state_x_.a - prev_ax) / dt,
        (state_y_.a - prev_ay) / dt,
        (state_z_.a - prev_az) / dt};
    return result;
  }

 private:
  void stepAxis(double target_v, double dt, const AxisConfig& ax, AxisState& st) const {
    const double v_err = target_v - st.v;
    const bool decelerating =
        (st.v * v_err < 0.0) ||
        (std::abs(target_v) < std::abs(st.v) && st.v * target_v >= 0.0);
    const double a_lim = decelerating ? ax.max_decel : ax.max_accel;

    if (cfg_.follow_shaped_input) {
      // Bound the finite differences of the published velocity samples, rather
      // than invert an endpoint acceleration (which amplifies receipt jitter).
      // Reference slope allows following a moving ramp; the original braking
      // bound still slows convergence when that reference stops changing.
      const double previous_ref = st.has_prev_ref ? st.prev_ref : st.v;
      const double ref_accel = (target_v - previous_ref) / dt;
      // Leave one sample's braking distance before a hard velocity boundary.
      const double jerk_step = ax.max_jerk * dt;
      const double brake_bound = std::sqrt(jerk_step * jerk_step +
                                           2.0 * ax.max_jerk * std::abs(v_err)) - jerk_step;
      // Use the stricter of the original acceleration/deceleration limits so a
      // velocity reversal cannot abruptly shrink the allowed acceleration and
      // create a jerk spike. Mandatory zero stops still reset outside this path.
      const double follow_limit = std::min(ax.max_accel, ax.max_decel);
      const double bound = std::min(follow_limit, std::abs(ref_accel) + brake_bound);
      const double desired_accel = std::clamp(v_err / dt, -bound, bound);
      const double change = std::clamp(desired_accel - st.a,
                                      -ax.max_jerk * dt, ax.max_jerk * dt);
      st.a = std::clamp(st.a + change, -follow_limit, follow_limit);
      st.v += st.a * dt;
      st.prev_ref = target_v;
      st.has_prev_ref = true;
      return;
    }

    const double snap_velocity_eps = std::min(
        cfg_.velocity_snap_eps, 0.25 * ax.max_jerk * dt * dt);
    if (std::abs(v_err) <= snap_velocity_eps &&
        std::abs(st.a) <= cfg_.accel_snap_eps) {
      st.v = target_v;
      st.a = 0.0;
      st.prev_ref = target_v;
      st.has_prev_ref = true;
      return;
    }

    double a_ff = 0.0;
    if (st.has_prev_ref && dt > 1e-6) {
      a_ff = cfg_.feedforward_gain * (target_v - st.prev_ref) / dt;
    }
    st.prev_ref = target_v;
    st.has_prev_ref = true;

    const double a_brake_bound =
        (ax.max_jerk > 0.0) ? std::sqrt(2.0 * ax.max_jerk * std::abs(v_err)) : a_lim;
    const double a_bound = std::min(a_lim, a_brake_bound);
    const double a_des =
        std::clamp(cfg_.accel_gain * v_err + a_ff, -a_bound, a_bound);

    const double max_da = ax.max_jerk * dt;
    const double da = std::clamp(a_des - st.a, -max_da, max_da);
    double a_next = std::clamp(st.a + da, -a_lim, a_lim);
    double v_next = st.v + 0.5 * (st.a + a_next) * dt;

    if ((v_err > 0.0 && v_next > target_v) || (v_err < 0.0 && v_next < target_v)) {
      if (std::abs(a_next) <= max_da * 2.0 + cfg_.accel_snap_eps) {
        v_next = target_v;
        a_next = 0.0;
      }
    }

    st.v = v_next;
    st.a = a_next;
  }

  MotionSmootherConfig cfg_;
  AxisState state_x_;
  AxisState state_y_;
  AxisState state_z_;
};

}  // namespace go2_simulation
