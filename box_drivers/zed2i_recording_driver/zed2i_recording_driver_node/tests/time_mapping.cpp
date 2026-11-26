#include <gtest/gtest.h>

#include <zed2i_recording_driver/time_mapping.hpp>

namespace {
using zed_recording::TimeMappingMonitor;
constexpr int64_t kMs = 1'000'000, kSecond = 1'000'000'000;

// 400 Hz IMU samples from t: SDK stamps = host time + sdk_error, read delay ms after the stamp.
void feed(TimeMappingMonitor& monitor, int64_t& t, int samples, int64_t sdk_error, int64_t delay = 2 * kMs) {
  for (int i = 0; i < samples; ++i, t += 2'500'000) monitor.addSample(t + delay, t + sdk_error);
}

TEST(TimeMapping, HostClockStepIsDetectedSlewIsNot) {
  TimeMappingMonitor monitor;
  EXPECT_FALSE(monitor.clockStepped(1000 * kSecond, 5 * kSecond));
  EXPECT_FALSE(monitor.clockStepped(1000 * kSecond + kMs + 2, 5 * kSecond + kMs));  // 2 ns slew
  // phc2sys steps the clock by 1.43 s (the dubendorf session) or 46 years (the boot at 1980).
  EXPECT_TRUE(monitor.clockStepped(1001 * kSecond + 433 * kMs, 5 * kSecond + 2 * kMs));
  EXPECT_FALSE(monitor.clockStepped(1001 * kSecond + 434 * kMs, 5 * kSecond + 3 * kMs));
  EXPECT_TRUE(monitor.clockStepped(1'770'000'000 * kSecond, 5 * kSecond + 4 * kMs));
}

TEST(TimeMapping, FreshMappingIsNotStaleAndNeedsNoCorrection) {
  TimeMappingMonitor monitor;
  int64_t t = 1000 * kSecond;
  feed(monitor, t, 2000, -2 * kMs);  // healthy sessions: SDK stamps ~2 ms ahead of arrival
  EXPECT_FALSE(monitor.stale());
  EXPECT_EQ(monitor.correctionNs(), 0);
}

TEST(TimeMapping, MappingLeftBehindByAHostCorrectionIsStaleAndMeasured) {
  TimeMappingMonitor monitor;
  int64_t t = 1000 * kSecond;
  feed(monitor, t, 400, 0);
  // The host clock is corrected 1.43 s forward by a slew the step check cannot see; the SDK keeps its old mapping,
  // so its stamps fall 1.43 s behind the host clock.
  feed(monitor, t, 400, -1430 * kMs);
  EXPECT_TRUE(monitor.stale());
  EXPECT_EQ(monitor.correctionNs(), 1430 * kMs);
  monitor.reset();  // camera re-opened: fresh mapping
  EXPECT_FALSE(monitor.stale());
  EXPECT_EQ(monitor.correctionNs(), 0);
  feed(monitor, t, 800, 0);
  EXPECT_FALSE(monitor.stale());
}

TEST(TimeMapping, UsbDelaySpikesDoNotMakeItStale) {
  TimeMappingMonitor monitor;
  int64_t t = 1000 * kSecond;
  feed(monitor, t, 400, 0);
  for (int i = 0; i < 4000; ++i, t += 2'500'000) monitor.addSample(t + (i % 7 == 0 ? 80 * kMs : 2 * kMs), t);
  EXPECT_FALSE(monitor.stale());
}
}  // namespace
