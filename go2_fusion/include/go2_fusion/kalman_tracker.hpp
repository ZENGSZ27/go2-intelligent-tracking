#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

#include <Eigen/Dense>

namespace go2_fusion {

struct KalmanConfig {
  double process_noise_acc{1.5};     // m/s^2 std for constant-velocity acceleration noise
  double meas_noise_pos{0.08};       // m position measurement std
  double init_pos_var{0.25};         // m^2
  double init_vel_var{1.00};         // (m/s)^2
  double max_speed_mps{4.0};         // clamp unrealistic velocity spikes
  double bridge_max_sec{0.40};       // max duration to bridge LiDAR miss via Kalman prediction
  double bridge_max_pos_var{0.30};   // max positional variance (m^2) allowed for distance_valid=true
  double mahalanobis_gate_sq{9.0};   // gating threshold; rejects transient foreground snaps
  int reanchor_reject_count{15};     // sustained out-of-gate detections before re-anchoring track
  double reanchor_min_age_sec{1.80}; // min age since last in-gate update before re-anchoring
  double track_expire_sec{8.0};      // prune stale tracks not updated within this time
};

struct KalmanState2D {
  double x{0.0};
  double y{0.0};
  double z{0.5};
  double vx{0.0};
  double vy{0.0};
  double max_pos_var{0.0};
  double age_since_meas_sec{0.0};
  bool valid{false};
};

/**
 * @brief 2D constant-velocity Kalman filter [x, y, vx, vy]^T with smoothed height z.
 */
class TargetKalmanFilter2D {
 public:
  explicit TargetKalmanFilter2D(const KalmanConfig& cfg = KalmanConfig{}) : cfg_(cfg) {
    reset();
  }

  void reset() {
    initialized_ = false;
    x_.setZero();
    P_.setZero();
    z_ = 0.5;
    last_predict_sec_ = 0.0;
    last_meas_sec_ = 0.0;
    last_update_sec_ = -std::numeric_limits<double>::infinity();
    meas_count_ = 0;
  }

  void initialize(double mx, double my, double mz, double stamp_sec) {
    x_ << mx, my, 0.0, 0.0;
    P_.setZero();
    P_(0, 0) = cfg_.init_pos_var;
    P_(1, 1) = cfg_.init_pos_var;
    P_(2, 2) = cfg_.init_vel_var;
    P_(3, 3) = cfg_.init_vel_var;
    z_ = mz;
    last_predict_sec_ = stamp_sec;
    last_meas_sec_ = stamp_sec;
    last_update_sec_ = stamp_sec;
    meas_count_ = 1;
    consecutive_rejects_ = 0;
    initialized_ = true;
  }

  void predictTo(double stamp_sec) {
    if (!initialized_ || !std::isfinite(stamp_sec)) return;
    double dt = stamp_sec - last_predict_sec_;
    if (dt <= 1e-6) {
      return;
    }
    dt = std::min(dt, 1.0);

    Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
    F(0, 2) = dt;
    F(1, 3) = dt;

    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    const double q_var = cfg_.process_noise_acc * cfg_.process_noise_acc;

    Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
    Q(0, 0) = 0.25 * dt4 * q_var;
    Q(0, 2) = 0.50 * dt3 * q_var;
    Q(2, 0) = 0.50 * dt3 * q_var;
    Q(2, 2) = dt2 * q_var;

    Q(1, 1) = 0.25 * dt4 * q_var;
    Q(1, 3) = 0.50 * dt3 * q_var;
    Q(3, 1) = 0.50 * dt3 * q_var;
    Q(3, 3) = dt2 * q_var;

    x_ = F * x_;
    P_ = F * P_ * F.transpose() + Q;
    last_predict_sec_ = stamp_sec;
  }

  bool update(double mx, double my, double mz, double stamp_sec) {
    if (!std::isfinite(mx) || !std::isfinite(my) || !std::isfinite(mz) ||
        !std::isfinite(stamp_sec)) {
      return false;
    }
    if (!initialized_) {
      initialize(mx, my, mz, stamp_sec);
      return true;
    }

    // Camera frames may reuse a LiDAR cloud. Assimilate each sensor sample
    // once, including rejected samples, and never update a future state with
    // an older observation.
    if (stamp_sec <= last_update_sec_ + 1e-6 || stamp_sec < last_predict_sec_ - 1e-6) return false;
    last_update_sec_ = stamp_sec;

    predictTo(stamp_sec);

    Eigen::Matrix<double, 2, 4> H = Eigen::Matrix<double, 2, 4>::Zero();
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;

    const double r_var = cfg_.meas_noise_pos * cfg_.meas_noise_pos;
    Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * r_var;

    const Eigen::Vector2d z_meas(mx, my);
    const Eigen::Vector2d y = z_meas - H * x_;
    const Eigen::Matrix2d S = H * P_ * H.transpose() + R;

    const double mahal_sq = y.transpose() * S.inverse() * y;
    if (mahal_sq > cfg_.mahalanobis_gate_sq && meas_count_ >= 2) {
      consecutive_rejects_ += 1;
      if (consecutive_rejects_ >= std::max(1, cfg_.reanchor_reject_count) &&
          (stamp_sec - last_meas_sec_) >= cfg_.reanchor_min_age_sec) {
        // Target genuinely relocated over sustained frames -> re-anchor state.
        initialize(mx, my, mz, stamp_sec);
        return true;
      }
      // Reject transient foreground occlusion snap (keep Kalman prediction clean).
      return false;
    }
    consecutive_rejects_ = 0;

    const Eigen::Matrix<double, 4, 2> K = P_ * H.transpose() * S.inverse();
    x_ = x_ + K * y;
    const Eigen::Matrix4d I = Eigen::Matrix4d::Identity();
    const Eigen::Matrix4d IKH = I - K * H;
    P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();

    const double spd = std::hypot(x_(2), x_(3));
    if (spd > cfg_.max_speed_mps && spd > 1e-6) {
      const double scale = cfg_.max_speed_mps / spd;
      x_(2) *= scale;
      x_(3) *= scale;
    }

    z_ = 0.65 * z_ + 0.35 * mz;
    last_meas_sec_ = stamp_sec;
    meas_count_ += 1;
    return true;
  }

  bool canBridgeMiss(double stamp_sec) const {
    if (!initialized_) return false;
    const double age = stamp_sec - last_meas_sec_;
    if (age < 0.0 || age > cfg_.bridge_max_sec) {
      return false;
    }
    const double max_var = projectState(stamp_sec).max_pos_var;
    return std::isfinite(max_var) && max_var <= cfg_.bridge_max_pos_var;
  }

  KalmanState2D state(double stamp_sec) const {
    KalmanState2D st;
    if (!initialized_) return st;
    st.x = x_(0);
    st.y = x_(1);
    st.z = z_;
    st.vx = x_(2);
    st.vy = x_(3);
    st.max_pos_var = std::max(P_(0, 0), P_(1, 1));
    st.age_since_meas_sec = std::max(0.0, stamp_sec - last_meas_sec_);
    st.valid = true;
    return st;
  }

  // Project a copy for image-time association/output without advancing the
  // sensor-time posterior. A cloud can be slightly newer than its paired image;
  // CV retrodiction keeps that output in the image's declared frame/time too.
  KalmanState2D projectState(double stamp_sec) const {
    auto st = state(stamp_sec);
    if (!initialized_ || !std::isfinite(stamp_sec)) return KalmanState2D{};
    const double dt = std::clamp(stamp_sec - last_predict_sec_, -1., 1.);
    st.x += st.vx * dt;
    st.y += st.vy * dt;
    const double q = .25 * std::pow(dt, 4) * cfg_.process_noise_acc * cfg_.process_noise_acc;
    const double px = P_(0, 0) + 2. * dt * P_(0, 2) + dt * dt * P_(2, 2) + q;
    const double py = P_(1, 1) + 2. * dt * P_(1, 3) + dt * dt * P_(3, 3) + q;
    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(st.x) || !std::isfinite(st.y)) {
      st.valid = false;
      st.max_pos_var = std::numeric_limits<double>::infinity();
      return st;
    }
    st.max_pos_var = std::max(0., std::max(px, py));
    return st;
  }

  bool initialized() const { return initialized_; }
  double lastMeasSec() const { return last_meas_sec_; }
  int measCount() const { return meas_count_; }

 private:
  KalmanConfig cfg_;
  bool initialized_{false};
  Eigen::Vector4d x_{Eigen::Vector4d::Zero()};
  Eigen::Matrix4d P_{Eigen::Matrix4d::Zero()};
  double z_{0.5};
  double last_predict_sec_{0.0};
  double last_meas_sec_{0.0};
  double last_update_sec_{-std::numeric_limits<double>::infinity()};
  int meas_count_{0};
  int consecutive_rejects_{0};
};

/**
 * @brief Registry managing per-target 2D Kalman filters with automatic stale pruning.
 */
class MultiTargetKalmanBank {
 public:
  explicit MultiTargetKalmanBank(const KalmanConfig& cfg = KalmanConfig{}) : cfg_(cfg) {}

  void updateConfig(const KalmanConfig& cfg) { cfg_ = cfg; }

  TargetKalmanFilter2D& getOrCreate(int target_id) {
    auto it = tracks_.find(target_id);
    if (it == tracks_.end()) {
      it = tracks_.emplace(target_id, TargetKalmanFilter2D(cfg_)).first;
    }
    return it->second;
  }

  TargetKalmanFilter2D* find(int target_id) {
    auto it = tracks_.find(target_id);
    return (it != tracks_.end()) ? &it->second : nullptr;
  }

  void pruneStale(double now_sec) {
    for (auto it = tracks_.begin(); it != tracks_.end();) {
      if (it->second.initialized() &&
          (now_sec - it->second.lastMeasSec()) > cfg_.track_expire_sec) {
        it = tracks_.erase(it);
      } else {
        ++it;
      }
    }
  }

  size_t size() const { return tracks_.size(); }

 private:
  KalmanConfig cfg_;
  std::unordered_map<int, TargetKalmanFilter2D> tracks_;
};

}  // namespace go2_fusion
