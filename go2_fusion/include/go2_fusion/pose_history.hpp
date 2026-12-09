#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <optional>

namespace go2_fusion {

struct TimedPose2D {
  double stamp{0.0};
  double x{0.0}, y{0.0}, yaw{0.0};
  double vx{0.0}, vy{0.0}, wz{0.0};  // body-frame twist
};

// Short timestamped odometry history. Missing or malformed poses are not
// replaced by the latest pose: that would invent motion in world-frame targets.
class PoseHistory2D {
 public:
  bool add(const TimedPose2D& pose) {
    if (!finite(pose) || (!poses_.empty() && pose.stamp < poses_.back().stamp)) return false;
    if (!poses_.empty() && pose.stamp == poses_.back().stamp) poses_.back() = pose;
    else poses_.push_back(pose);
    while (poses_.size() > 1 &&
           (poses_.back().stamp - poses_.front().stamp > 2.0 || poses_.size() > 256)) {
      poses_.pop_front();
    }
    return true;
  }

  void clear() { poses_.clear(); }

  std::optional<TimedPose2D> sample(double stamp, double max_extrapolation_sec = .04) const {
    if (poses_.empty() || !std::isfinite(stamp) ||
        !std::isfinite(max_extrapolation_sec) || max_extrapolation_sec < 0.) return std::nullopt;
    if (stamp < poses_.front().stamp) return extrapolate(poses_.front(), stamp, max_extrapolation_sec);
    if (stamp > poses_.back().stamp) return extrapolate(poses_.back(), stamp, max_extrapolation_sec);
    auto next = std::lower_bound(poses_.begin(), poses_.end(), stamp,
                                [](const auto& pose, double time) { return pose.stamp < time; });
    if (next->stamp == stamp) return *next;
    const auto& previous = *std::prev(next);
    const double span = next->stamp - previous.stamp;
    if (span > .10 + 1e-9) return std::nullopt;
    const double u = (stamp - previous.stamp) / span;
    TimedPose2D out{stamp,
                   previous.x + u * (next->x - previous.x),
                   previous.y + u * (next->y - previous.y),
                   wrap(previous.yaw + u * wrap(next->yaw - previous.yaw)),
                   previous.vx + u * (next->vx - previous.vx),
                   previous.vy + u * (next->vy - previous.vy),
                   previous.wz + u * (next->wz - previous.wz)};
    return finite(out) ? std::optional<TimedPose2D>(out) : std::nullopt;
  }

 private:
  static bool finite(const TimedPose2D& p) {
    return std::isfinite(p.stamp) && std::isfinite(p.x) && std::isfinite(p.y) &&
           std::isfinite(p.yaw) && std::isfinite(p.vx) && std::isfinite(p.vy) && std::isfinite(p.wz);
  }
  static double wrap(double yaw) { return std::atan2(std::sin(yaw), std::cos(yaw)); }
  static std::optional<TimedPose2D> extrapolate(const TimedPose2D& p, double stamp, double limit) {
    const double dt = stamp - p.stamp;
    if (std::abs(dt) > limit + 1e-9) return std::nullopt;
    double dx = p.vx * dt, dy = p.vy * dt;
    if (std::abs(p.wz) > 1e-6) {
      const double angle = p.wz * dt;
      dx = (p.vx * std::sin(angle) + p.vy * (std::cos(angle) - 1.)) / p.wz;
      dy = (p.vx * (1. - std::cos(angle)) + p.vy * std::sin(angle)) / p.wz;
    }
    auto out = p;
    out.stamp = stamp;
    out.x += std::cos(p.yaw) * dx - std::sin(p.yaw) * dy;
    out.y += std::sin(p.yaw) * dx + std::cos(p.yaw) * dy;
    out.yaw = wrap(p.yaw + p.wz * dt);
    return finite(out) ? std::optional<TimedPose2D>(out) : std::nullopt;
  }
  std::deque<TimedPose2D> poses_;
};

}  // namespace go2_fusion
