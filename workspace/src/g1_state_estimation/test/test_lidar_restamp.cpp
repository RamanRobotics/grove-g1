/**
 * @file test_lidar_restamp.cpp
 * @brief The restamp policy: what it adds, and that the scans it emits still go forward in time.
 */

#include <gmock/gmock.h>

#include <cmath>
#include <cstdint>

#include "g1_state_estimation/lidar_restamp.hpp"

namespace
{

using g1_state_estimation::LidarRestamp;
using g1_state_estimation::RestampConfig;
using g1_state_estimation::RestampMode;

constexpr std::int64_t kScanNs = 100000000;  // 10 Hz
constexpr std::int64_t kSecNs  = 1000000000;

std::int64_t seconds(double s)
{
    return static_cast<std::int64_t>(std::llround(s * 1.0e9));
}

TEST(LidarRestamp, OffLeavesEveryStampAlone)
{
    RestampConfig config;
    config.mode = RestampMode::kOff;
    LidarRestamp policy(config);

    const std::int64_t stamp = 1000 * kSecNs;
    EXPECT_EQ(policy.restamp(stamp, stamp + seconds(2.3)), stamp);
    // Still measures, so it can report the lag without changing anything.
    EXPECT_NEAR(policy.lastLagS(), 2.3, 1e-9);
    EXPECT_DOUBLE_EQ(policy.offsetS(), 0.0);
}

TEST(LidarRestamp, FixedAddsTheConfiguredOffset)
{
    RestampConfig config;
    config.mode           = RestampMode::kFixed;
    config.fixed_offset_s = 2.3;
    LidarRestamp policy(config);

    const std::int64_t stamp = 1000 * kSecNs;
    EXPECT_EQ(policy.restamp(stamp, stamp + seconds(2.3)), stamp + seconds(2.3));
}

TEST(LidarRestamp, AutoLandsTheFirstScanOnItsArrivalTime)
{
    LidarRestamp policy{ RestampConfig{} };

    const std::int64_t stamp = 1000 * kSecNs;
    const std::int64_t now   = stamp + seconds(2.3);

    // The first scan takes the whole lag at once, rather than ramping up from nothing.
    EXPECT_EQ(policy.restamp(stamp, now), now);
}

TEST(LidarRestamp, AutoFollowsTheFloorOfAJitteryLag)
{
    LidarRestamp policy{ RestampConfig{} };

    // 2.30 to 2.40 s of lag: the queueing varies, the fixed part does not.
    std::int64_t stamp = 1000 * kSecNs;
    for (int i = 0; i < 200; ++i)
    {
        const double jitter = (i % 5) * 0.025;
        policy.restamp(stamp, stamp + seconds(2.3 + jitter));
        stamp += kScanNs;
    }

    EXPECT_NEAR(policy.windowMinLagS(), 2.3, 1e-6);
    EXPECT_NEAR(policy.offsetS(), 2.3, 0.006);
}

TEST(LidarRestamp, AutoKeepsStampsIncreasingWhenTheLagCollapses)
{
    LidarRestamp policy{ RestampConfig{} };

    std::int64_t stamp = 1000 * kSecNs;
    std::int64_t last  = 0;
    // 2.3 s of lag for 5 s, then the delay is fixed at the source and the lag drops to 50 ms.
    for (int i = 0; i < 200; ++i)
    {
        const double       lag = i < 50 ? 2.3 : 0.05;
        const std::int64_t out = policy.restamp(stamp, stamp + seconds(lag));
        EXPECT_GT(out, last) << "scan " << i;
        last = out;
        stamp += kScanNs;
    }
    // A scan that goes back in time makes FAST-LIO clear its buffers.
    EXPECT_EQ(policy.guardHits(), 0U) << "the slew limit should keep it increasing unaided";
}

TEST(LidarRestamp, OffsetNeverMovesFasterThanTheSlewLimit)
{
    RestampConfig config;
    config.max_slew_s = 0.005;
    LidarRestamp policy(config);

    std::int64_t stamp  = 1000 * kSecNs;
    double       before = 0.0;
    for (int i = 0; i < 100; ++i)
    {
        const double lag = i < 20 ? 2.3 : 1.0;
        policy.restamp(stamp, stamp + seconds(lag));
        if (i > 0)
        {
            EXPECT_LE(std::abs(policy.offsetS() - before), 0.005 + 1e-9) << "scan " << i;
        }
        before = policy.offsetS();
        stamp += kScanNs;
    }
}

TEST(LidarRestamp, RefusesALagThatMeansTheClocksDisagree)
{
    LidarRestamp policy{ RestampConfig{} };

    const std::int64_t stamp = 1000 * kSecNs;
    // A minute old is not a queue, it is a clock offset.
    EXPECT_EQ(policy.restamp(stamp, stamp + 60 * kSecNs), stamp);
    EXPECT_TRUE(policy.saturated());
}

TEST(LidarRestamp, DoesNotApplyANegativeLag)
{
    LidarRestamp policy{ RestampConfig{} };

    // A stamp ahead of the clock: moving it further ahead would only make it worse.
    const std::int64_t stamp = 1000 * kSecNs;
    EXPECT_EQ(policy.restamp(stamp, stamp - seconds(0.5)), stamp);
    EXPECT_DOUBLE_EQ(policy.offsetS(), 0.0);
}

TEST(LidarRestamp, FixedStillNeverGoesBackwards)
{
    RestampConfig config;
    config.mode           = RestampMode::kFixed;
    config.fixed_offset_s = 1.0;
    LidarRestamp policy(config);

    const std::int64_t stamp = 1000 * kSecNs;
    const std::int64_t first = policy.restamp(stamp, stamp);
    // A repeated stamp: one nanosecond later, not equal and not earlier.
    EXPECT_EQ(policy.restamp(stamp, stamp), first + 1);
    EXPECT_EQ(policy.guardHits(), 1U);
}

}  // namespace
