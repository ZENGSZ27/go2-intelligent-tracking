#pragma once
#include <cmath>
#include <cstdint>
namespace go2_navigation {
// Only excludes odometry as a heading *source*; cannot request motion or a brake.
class BypassPriorGuard {
 public:
  void selected(std::int64_t now,bool bypass,double chosen_vy,double requested_vy) {
    const bool lateral=bypass && std::isfinite(chosen_vy) && std::isfinite(requested_vy) &&
      std::abs(chosen_vy)>.03 && std::abs(chosen_vy-requested_vy)>.03;
    if (lateral || active_) last_end_=now;
    active_=lateral;
  }
  bool allows(std::int64_t first_sample) const {return !active_ && first_sample>last_end_;}
 private:
  bool active_{};
  std::int64_t last_end_{};
};
}
