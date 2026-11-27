#ifndef G1_STATE_ESTIMATION__LIDAR_RESTAMP_HPP_
#define G1_STATE_ESTIMATION__LIDAR_RESTAMP_HPP_

/**
 * @file lidar_restamp.hpp
 * @brief How far to move a LiDAR scan's header stamp, free of ROS so it tests without a node.
 *
 * Background. livox_ros_driver2 stamps a scan with the host time its first packet arrived (when
 * the Mid360 is not time-synced) but publishes it later, so `now - header.stamp` is a delivery
 * lag, not a clock error. On the G1 it measured about 2.3 s on /livox/custom_msg and none on
 * /livox/imu, which the driver stamps the same way.
 *
 * Moving the stamp forward by that lag makes the scan look fresh, but the scan still holds what
 * the sensor saw `lag` seconds earlier, and nothing moves the IMU with it. FAST-LIO pairs the
 * two by stamp, so after this the scan is deskewed and propagated with IMU samples from `lag`
 * later. Use it to measure and to A/B, not as a substitute for removing the delay at its source.
 */

#include <cstdint>
#include <deque>
#include <utility>

namespace g1_state_estimation
{

enum class RestampMode
{
    kOff,    ///< Leave every stamp alone; still measures the lag.
    kFixed,  ///< Add `fixed_offset_s` to every stamp.
    kAuto,   ///< Add the smallest lag seen over the last `window_s`, slew-limited.
};

struct RestampConfig
{
    RestampMode mode           = RestampMode::kAuto;
    double      fixed_offset_s = 0.0;
    /// kAuto: the window the minimum lag is taken over. Long enough to hold the floor of the
    /// lag through a burst of queueing, short enough to follow a real change.
    double window_s = 10.0;
    /// kAuto: a lag above this is not applied. A stamp seconds-to-minutes old means the clocks
    /// disagree, which a shift would hide rather than fix.
    double max_offset_s = 10.0;
    /// kAuto: the offset moves at most this much per scan. Below the scan period, so the
    /// restamped sequence stays increasing when the lag falls.
    double max_slew_s = 0.005;
};

class LidarRestamp
{
public:
    explicit LidarRestamp(const RestampConfig& config);

    /**
     * @brief The stamp to publish for a scan.
     * @param stamp_ns the scan's header stamp, system-clock nanoseconds.
     * @param now_ns the system clock at receipt, same epoch.
     *
     * Never returns a stamp at or before the previous one, in any mode but kOff: FAST-LIO clears
     * its buffers when a scan goes back in time.
     */
    std::int64_t restamp(std::int64_t stamp_ns, std::int64_t now_ns);

    /// `now - stamp` of the last scan, seconds. Negative if the stamp is ahead of the clock.
    double lastLagS() const { return toS(last_lag_ns_); }
    /// Smallest lag in the window (kAuto), seconds; the last lag otherwise.
    double windowMinLagS() const { return toS(window_min_ns_); }
    /// What the last scan's stamp was moved by, seconds.
    double offsetS() const { return toS(offset_ns_); }
    /// Scans whose stamp had to be pushed forward to stay increasing.
    std::uint64_t guardHits() const { return guard_hits_; }
    /// The window minimum exceeded `max_offset_s` and was not applied.
    bool saturated() const { return saturated_; }

private:
    static double toS(std::int64_t ns) { return static_cast<double>(ns) / 1.0e9; }
    static std::int64_t toNs(double seconds);
    std::int64_t autoTarget(std::int64_t lag_ns, std::int64_t now_ns);

    RestampConfig config_;

    // (arrival time, lag) for each scan in the window.
    std::deque<std::pair<std::int64_t, std::int64_t>> window_;

    std::int64_t  last_lag_ns_   = 0;
    std::int64_t  window_min_ns_ = 0;
    std::int64_t  offset_ns_     = 0;
    std::int64_t  last_out_ns_   = 0;
    std::uint64_t guard_hits_    = 0;
    bool          initialised_   = false;
    bool          have_last_out_ = false;
    bool          saturated_     = false;
};

}  // namespace g1_state_estimation

#endif  // G1_STATE_ESTIMATION__LIDAR_RESTAMP_HPP_
