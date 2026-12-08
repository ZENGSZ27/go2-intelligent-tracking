// Gazebo Classic 11 paces World::Step with common::Time::GetWallTime.
// WSL realtime corrections can otherwise stop physics until time catches up.
// Preload into gzserver only: do not override libc clocks or ROS timestamps.
#include <chrono>
#include <gazebo/common/Time.hh>

namespace {
struct ClockAnchor
{
  const std::chrono::system_clock::time_point epoch = std::chrono::system_clock::now();
  const std::chrono::steady_clock::time_point origin = std::chrono::steady_clock::now();
};
}

const gazebo::common::Time &gazebo::common::Time::GetWallTime()
{
  static const ClockAnchor anchor;
  const auto elapsed = std::chrono::steady_clock::now() - anchor.origin;
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    anchor.epoch.time_since_epoch() + elapsed).count();
  // Gazebo's ABI returns a reference. Keep each calling thread's result stable
  // until its next call, without the original cross-thread shared mutable Time.
  thread_local Time value(0, 0);
  value.Set(static_cast<int32_t>(ns / 1000000000),
    static_cast<int32_t>(ns % 1000000000));
  return value;
}

void gazebo::common::Time::SetToWallTime()
{
  // The distribution library binds its own implementation locally, so override
  // this entry point too instead of mixing corrected and raw pacing timestamps.
  *this = GetWallTime();
}
