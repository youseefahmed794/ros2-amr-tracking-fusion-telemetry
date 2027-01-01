#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

namespace amr_control
{
// Optional bounded, observation-only trace. No per-tick I/O, no ROS publisher,
// no control decisions; disabled unless the dedicated capture sets its path.
class StartupTrace
{
public:
  static constexpr double unknown = std::numeric_limits<double>::quiet_NaN();
  StartupTrace()
  {
    const char * directory = std::getenv("AMR_STARTUP_DIAGNOSTICS_DIR");
    if (directory && *directory) {
      path_ = std::string(directory) + "/controller-startup.csv";
      events_.reserve(limit);
    }
  }

  bool enabled() const noexcept {return !path_.empty();}

  // Each channel records only reason transitions, with a hard total cap.
  // ROS time and steady time are different clocks; do not subtract one
  // from the other. All event labels are static string literals.
  void record(
    size_t channel, const char * reason, int64_t ros_ns,
    int64_t source_ns = -1, double age = unknown, double dt = unknown,
    double elapsed = unknown, double v = unknown, double w = unknown)
  {
    if (!enabled() || channel >= last_.size()) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    if (last_[channel] && std::strcmp(last_[channel], reason) == 0) {return;}
    last_[channel] = reason;
    if (events_.size() >= limit) {++dropped_; return;}
    const auto mono = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    events_.push_back({channel, reason, ros_ns, mono, source_ns, age, dt, elapsed, v, w});
  }

  ~StartupTrace()
  {
    if (!enabled()) {return;}
    std::ofstream out(path_);
    out << "channel,reason,ros_ns,steady_ns,source_ns,age_sec,dt_sec,elapsed_sec,v_cmd,omega_cmd\n";
    out << std::setprecision(17);
    for (const auto & e : events_) {
      out << e.channel << ',' << e.reason << ',' << e.ros_ns << ',' << e.steady_ns << ','
          << e.source_ns;
      for (double x : {e.age, e.dt, e.elapsed, e.v, e.w}) {
        out << ',';
        if (std::isfinite(x)) {out << x;}
      }
      out << '\n';
    }
    // A cap hit is explicit, not a fabricated state transition.
    out << "# dropped_transitions=" << dropped_ << '\n';
  }

private:
  struct Event
  {
    size_t channel;
    const char * reason;
    int64_t ros_ns, steady_ns, source_ns;
    double age, dt, elapsed, v, w;
  };
  static constexpr size_t limit = 128;
  std::string path_;
  std::mutex mutex_;
  std::array<const char *, 3> last_{};
  std::vector<Event> events_;
  size_t dropped_{0};
};
}  // namespace amr_control
