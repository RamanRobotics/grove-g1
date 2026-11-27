/**
 * @file lidar_restamp.cpp
 * @brief How far to move a LiDAR scan's header stamp. See the header for why that is risky.
 */

#include "g1_state_estimation/lidar_restamp.hpp"

#include <algorithm>
#include <cmath>

namespace g1_state_estimation
{

LidarRestamp::LidarRestamp(const RestampConfig& config)
  : config_(config)
{
}

std::int64_t LidarRestamp::toNs(double seconds)
{
    return static_cast<std::int64_t>(std::llround(seconds * 1.0e9));
}

std::int64_t LidarRestamp::autoTarget(std::int64_t lag_ns, std::int64_t now_ns)
{
    window_.emplace_back(now_ns, lag_ns);
    const std::int64_t window_ns = toNs(config_.window_s);
    while (!window_.empty() && now_ns - window_.front().first > window_ns)
    {
        window_.pop_front();
    }

    // The minimum, not the mean: queueing only ever adds delay, so the smallest lag is the
    // nearest thing to the fixed part of it.
    std::int64_t floor_ns = window_.front().second;
    for (const auto& entry : window_)
    {
        floor_ns = std::min(floor_ns, entry.second);
    }
    window_min_ns_ = floor_ns;

    saturated_ = floor_ns > toNs(config_.max_offset_s);
    if (saturated_ || floor_ns < 0)
    {
        return 0;
    }
    return floor_ns;
}

std::int64_t LidarRestamp::restamp(std::int64_t stamp_ns, std::int64_t now_ns)
{
    const std::int64_t lag_ns = now_ns - stamp_ns;
    last_lag_ns_              = lag_ns;

    std::int64_t target_ns = 0;
    switch (config_.mode)
    {
        case RestampMode::kOff:
            window_min_ns_ = lag_ns;
            offset_ns_     = 0;
            return stamp_ns;
        case RestampMode::kFixed:
            window_min_ns_ = lag_ns;
            target_ns      = toNs(config_.fixed_offset_s);
            break;
        case RestampMode::kAuto:
            target_ns = autoTarget(lag_ns, now_ns);
            break;
    }

    if (!initialised_ || config_.mode == RestampMode::kFixed)
    {
        // The first scan takes the whole offset: ramping up from zero would run for minutes.
        offset_ns_   = target_ns;
        initialised_ = true;
    }
    else
    {
        const std::int64_t slew_ns = toNs(config_.max_slew_s);
        offset_ns_ += std::clamp(target_ns - offset_ns_, -slew_ns, slew_ns);
    }

    std::int64_t out_ns = stamp_ns + offset_ns_;
    if (have_last_out_ && out_ns <= last_out_ns_)
    {
        out_ns = last_out_ns_ + 1;
        ++guard_hits_;
    }
    last_out_ns_   = out_ns;
    have_last_out_ = true;
    return out_ns;
}

}  // namespace g1_state_estimation
