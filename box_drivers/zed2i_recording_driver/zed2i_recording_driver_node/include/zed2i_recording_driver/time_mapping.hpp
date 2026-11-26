#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <deque>

namespace zed_recording {

// The ZED SDK maps its camera clock to the host clock when the camera opens. If the host clock is set or corrected
// afterwards (the box boots at 1980 until PTP locks; the PTP master corrects itself once it has GNSS time), every SDK
// timestamp keeps the old offset for as long as the camera stays open. Recorded ZED IMU data was off by -1.55 to
// +1.47 s, constant per session, or stayed in 1980. This monitor notices both ways it happens:
//  - the host clock steps: CLOCK_REALTIME jumps against the monotonic clock between two checks;
//  - the mapping is stale: the delay from an SDK sensor stamp to its arrival on the host leaves its usual value.
// It does not touch the SDK; the node restarts the camera (or corrects stamps while a recording must go on).
class TimeMappingMonitor {
 public:
  struct Limits {
    int64_t clock_step_ns = 5'000'000;  // a realtime-vs-monotonic jump larger than this is a clock step
    int64_t drift_ns = 20'000'000;      // delivery floor moved this far from its value after open: stale mapping
    size_t window = 400;                // sensor samples (1 s of ZED IMU) per delivery floor
  };

  TimeMappingMonitor() = default;
  explicit TimeMappingMonitor(Limits limits) : limits_(limits) {}

  // Call regularly with the host's realtime and monotonic clocks; true when the realtime clock stepped since the last
  // call (a slew moves it by microseconds between calls, a step by milliseconds or more).
  bool clockStepped(int64_t realtime_ns, int64_t monotonic_ns) {
    const int64_t offset = realtime_ns - monotonic_ns;
    const bool stepped = has_offset_ && std::llabs(offset - last_offset_) > limits_.clock_step_ns;
    last_offset_ = offset;
    has_offset_ = true;
    return stepped;
  }

  // A new SDK sensor sample: host realtime when it was read, and its SDK timestamp.
  void addSample(int64_t arrival_ns, int64_t stamp_ns) {
    delays_.push_back(arrival_ns - stamp_ns);
    if (delays_.size() > limits_.window) delays_.pop_front();
    if (!has_reference_ && delays_.size() == limits_.window) {
      // The first full window after (re)opening: the mapping is fresh, so this is the camera's own delivery delay.
      reference_ns_ = floor();
      has_reference_ = true;
    }
  }

  // The SDK mapping no longer matches the host clock: the delivery floor of a full window left its reference.
  bool stale() const {
    return has_reference_ && delays_.size() == limits_.window && std::llabs(floor() - reference_ns_) > limits_.drift_ns;
  }

  // Host time minus SDK time beyond the camera's usual delivery delay: add it to SDK stamps while a restart waits.
  int64_t correctionNs() const { return has_reference_ && !delays_.empty() ? floor() - reference_ns_ : 0; }

  // After the camera was (re)opened, its stamps start from a fresh mapping.
  void reset() {
    delays_.clear();
    has_reference_ = false;
    reference_ns_ = 0;
  }

 private:
  int64_t floor() const { return *std::min_element(delays_.begin(), delays_.end()); }

  Limits limits_;
  std::deque<int64_t> delays_;
  int64_t last_offset_ = 0, reference_ns_ = 0;
  bool has_offset_ = false, has_reference_ = false;
};

}  // namespace zed_recording
