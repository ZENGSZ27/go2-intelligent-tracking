// Optional LD_PRELOAD probe. Forwards every rmw_publish unchanged and records
// image and opt-in pipeline call timing. Never use this to command hardware.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <dlfcn.h>
#include <fcntl.h>
#include <mutex>
#include <time.h>
#include <unistd.h>
#include "rmw/rmw.h"

namespace {
double monotonic() {
  timespec t{};
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + t.tv_nsec * 1e-9;
}
}

extern "C" rmw_ret_t rmw_publish(const rmw_publisher_t* publisher,
                                const void* message,
                                rmw_publisher_allocation_t* allocation) {
  using Publish = rmw_ret_t (*)(const rmw_publisher_t*, const void*, rmw_publisher_allocation_t*);
  // Python extensions and Gazebo plugins may load RMW with RTLD_LOCAL, outside
  // RTLD_NEXT's search scope. Resolve the original dispatcher by its handle.
  static Publish forward = []() {
    void* library = dlopen("librmw_implementation.so", RTLD_NOW | RTLD_LOCAL);
    return library ? reinterpret_cast<Publish>(dlsym(library, "rmw_publish")) : nullptr;
  }();
  if (!forward) return RMW_RET_ERROR;
  if (!publisher || !publisher->topic_name) return forward(publisher, message, allocation);
  const bool camera = std::strcmp(publisher->topic_name, "/camera/image_raw") == 0;
  const char* output = camera ? std::getenv("GO2_CAMERA_PUBLISH_TRACE") :
                               std::getenv("GO2_PIPELINE_PUBLISH_TRACE");
  const char* topics[] = {"/perception/target", "/tracking/cmd_vel", "/planning/cmd_vel",
                          "/control/cmd_vel", "/cmd_vel", "/cmd_vel_planar",
                          "/sim/motion_diagnostics", "/go2/cmd_vel_backend"};
  bool selected = camera;
  if (!camera && output) {
    for (const auto* topic : topics) selected |= std::strcmp(publisher->topic_name, topic) == 0;
  }
  if (!output || !selected) {
    return forward(publisher, message, allocation);
  }
  static std::once_flag opened[2];
  static int descriptors[2] = {-1, -1};
  const int channel = camera ? 0 : 1;
  std::call_once(opened[channel], [&]() {
    descriptors[channel] = open(output, O_WRONLY | O_CREAT | O_APPEND, 0600);
  });
  const int fd = descriptors[channel];
  double vx = 0., vy = 0., wz = 0.;
  const bool twist = std::strstr(publisher->topic_name, "cmd_vel") != nullptr;
  if (!camera && twist && message) {
    // C++ Twist is two Vector3 structs (six doubles), without a header.
    std::memcpy(&vx, message, sizeof(vx));
    std::memcpy(&vy, static_cast<const char*>(message) + sizeof(double), sizeof(vy));
    std::memcpy(&wz, static_cast<const char*>(message) + 5 * sizeof(double), sizeof(wz));
  }
  const auto pipeline_row = [&](const char* phase, double begin, double end, int result) {
    if (fd < 0) return;
    char row[350];
    const int count = std::snprintf(row, sizeof(row), "%s,%d,%.9f,%.9f,%.9f,%.9f,%.9f,%d,%s\n",
                                    phase, getpid(), begin, end, vx, vy, wz, result,
                                    publisher->topic_name);
    if (count > 0 && count < static_cast<int>(sizeof(row))) {
      const auto written = write(fd, row, static_cast<size_t>(count));
      (void)written;
    }
  };
  const double begin = monotonic();
  if (!camera) pipeline_row("begin", begin, 0., -1);
  const auto result = forward(publisher, message, allocation);
  const double end = monotonic();
  if (!camera) {
    pipeline_row("end", begin, end, result);
    return result;
  }
  // Gazebo's C++ Image starts with Header.stamp (int32 sec, uint32 nanosec).
  // The consumer log independently validates this stamp against received images.
  int32_t sec = 0;
  uint32_t nsec = 0;
  if (message) {
    std::memcpy(&sec, message, sizeof(sec));
    std::memcpy(&nsec, static_cast<const char*>(message) + sizeof(sec), sizeof(nsec));
  }
  if (fd >= 0) {
    char row[200];
    const int count = std::snprintf(row, sizeof(row), "%d,%.9f,%.9f,%d,%u,%d\n",
                                    getpid(), begin, end, sec, nsec, result);
    if (count > 0 && count < static_cast<int>(sizeof(row))) {
      const auto written = write(fd, row, static_cast<size_t>(count));
      (void)written;
    }
  }
  return result;
}
