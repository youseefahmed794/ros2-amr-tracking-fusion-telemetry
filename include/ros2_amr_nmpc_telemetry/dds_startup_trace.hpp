#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace amr_control
{
// Optional observation-only diagnostics. The callback timestamps are when
// callbacks execute, not exact middleware transition times. No per-tick I/O.
class DdsStartupTrace
{
public:
  DdsStartupTrace()
  {
    const char * dir = std::getenv("AMR_STARTUP_DIAGNOSTICS_DIR");
    const char * enabled = std::getenv("AMR_DDS_DIAGNOSTICS");
    if (dir && *dir && enabled && std::string(enabled) == "1") {
      path_ = std::string(dir) + "/controller-dds.csv";
      events_.reserve(limit);
    }
  }

  bool enabled() const noexcept {return !path_.empty();}

  void record(
    const char * event, int64_t ros_ns, int64_t source_ns = -1,
    int64_t current = -1, int64_t total = -1,
    int64_t current_change = 0, int64_t total_change = 0)
  {
    if (!enabled()) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    if (events_.size() >= limit) {++dropped_; return;}
    const auto mono = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    events_.push_back({event, ros_ns, mono, source_ns, current, total, current_change, total_change});
  }

  void first_receive(int64_t ros_ns, int64_t source_ns)
  {
    if (enabled() && !first_.load() && !first_.exchange(true)) {
      record("first_odom_callback_entry", ros_ns, source_ns);
    }
  }

  ~DdsStartupTrace()
  {
    if (!enabled()) {return;}
    std::ofstream out(path_);
    out << "event,ros_ns,steady_ns,source_ns,current_count,total_count,current_count_change,total_count_change\n";
    for (const auto & e : events_) {
      out << e.event << ',' << e.ros_ns << ',' << e.steady_ns << ',' << e.source_ns << ','
          << e.current << ',' << e.total << ',' << e.current_change << ',' << e.total_change << '\n';
    }
    out << "# dropped_events=" << dropped_ << '\n';
  }

private:
  struct Event
  {
    const char * event;
    int64_t ros_ns, steady_ns, source_ns, current, total, current_change, total_change;
  };
  static constexpr size_t limit = 128;
  std::string path_;
  std::mutex mutex_;
  std::atomic<bool> first_{false};
  std::vector<Event> events_;
  size_t dropped_{0};
};
}  // namespace amr_control
