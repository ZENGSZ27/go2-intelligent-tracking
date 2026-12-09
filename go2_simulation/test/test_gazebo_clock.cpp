#include <atomic>
#include <chrono>
#include <sys/syscall.h>
#include <thread>
#include <time.h>
#include <unistd.h>

#include <gazebo/common/Time.hh>
#include <gtest/gtest.h>

namespace {
std::atomic<long> realtime_offset_sec{0};
}

// Inject a clock correction in this test process only. The monotonic clock
// and the operating system's actual realtime clock are never modified.
extern "C" int clock_gettime(clockid_t clock_id, struct timespec *value) noexcept
{
  const int result = static_cast<int>(syscall(SYS_clock_gettime, clock_id, value));
  if (result == 0 && clock_id == CLOCK_REALTIME) {
    value->tv_sec += realtime_offset_sec.load();
  }
  return result;
}

TEST(GazeboClock, PacingAdvancesAcrossRealtimeCorrections)
{
  const auto before = gazebo::common::Time::GetWallTime();
  struct timespec raw_before{};
  clock_gettime(CLOCK_REALTIME, &raw_before);
  EXPECT_NEAR(before.Double(), raw_before.tv_sec + raw_before.tv_nsec * 1e-9, 0.05);

  realtime_offset_sec = -2;
  std::this_thread::sleep_for(std::chrono::milliseconds(25));
  const auto after = gazebo::common::Time::GetWallTime();
  gazebo::common::Time assigned;
  assigned.SetToWallTime();
  struct timespec raw_after{};
  clock_gettime(CLOCK_REALTIME, &raw_after);
  EXPECT_LT(raw_after.tv_sec + raw_after.tv_nsec * 1e-9,
    raw_before.tv_sec + raw_before.tv_nsec * 1e-9 - 1.0);
  EXPECT_GT((after - before).Double(), 0.0);
  EXPECT_LT((after - before).Double(), 0.5);
  EXPECT_GE(assigned.Double(), after.Double());

  realtime_offset_sec = 2;
  const auto forward = gazebo::common::Time::GetWallTime();
  EXPECT_GE(forward.Double(), after.Double());
  EXPECT_LT((forward - after).Double(), 0.5);
  realtime_offset_sec = 0;
}
