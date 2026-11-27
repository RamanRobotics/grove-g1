/**
 * @file g1_livox_restamp_node.cpp
 * @brief Moves the Livox CustomMsg stamp by the delivery lag the driver adds. Hardware only.
 *
 * Reads /livox/custom_msg, publishes /livox/custom_msg_restamped. The original topic is never
 * touched, so the rest of the stack keeps working whether or not this runs.
 *
 * Read lidar_restamp.hpp first. The lag is time between the driver stamping a scan and
 * publishing it, so a later stamp makes the scan look fresh without making it any newer, and
 * the IMU stays where it was. The periodic log prints both lags so that mismatch is visible.
 */

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <stdexcept>
#include <string>
#include <utility>

#include "g1_state_estimation/lidar_restamp.hpp"

namespace g1_state_estimation
{

namespace
{

RestampMode parseMode(const std::string& name)
{
    if (name == "off")
    {
        return RestampMode::kOff;
    }
    if (name == "fixed")
    {
        return RestampMode::kFixed;
    }
    if (name == "auto")
    {
        return RestampMode::kAuto;
    }
    throw std::invalid_argument("mode must be 'auto', 'fixed' or 'off', got '" + name + "'");
}

std::int64_t stampNs(const builtin_interfaces::msg::Time& stamp)
{
    return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

}  // namespace

class LivoxRestamp : public rclcpp::Node
{
public:
    LivoxRestamp()
      : rclcpp::Node("g1_livox_restamp")
      // The driver stamps with the system clock, so compare against it whatever use_sim_time says.
      , clock_(RCL_SYSTEM_TIME)
      , policy_(readConfig())
    {
        shift_timebase_ = declare_parameter<bool>("shift_timebase", true);
        const auto in   = declare_parameter<std::string>("input_topic", "/livox/custom_msg");
        const auto out =
            declare_parameter<std::string>("output_topic", "/livox/custom_msg_restamped");
        const auto imu = declare_parameter<std::string>("imu_topic", "/livox/imu");
        const auto log_period = declare_parameter<double>("log_period_s", 5.0);

        // Reliable and depth 20 in, the same out: what the driver publishes and FAST-LIO reads.
        pub_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(out, rclcpp::QoS(20));
        sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
            in, 
	    rclcpp::SensorData().keep_last(1),
	    //rclcpp::QoS(20),
            [this](livox_ros_driver2::msg::CustomMsg::UniquePtr msg) { onScan(std::move(msg)); });

        if (!imu.empty())
        {
            imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
                imu, rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
                    imu_lag_s_ = static_cast<double>(clock_.now().nanoseconds() -
                                                     stampNs(msg->header.stamp)) /
                                 1.0e9;
                    have_imu_ = true;
                });
        }

        log_timer_ = create_wall_timer(
            std::chrono::duration<double>(log_period), [this]() { report(); });

        if (mode_ != RestampMode::kOff)
        {
            RCLCPP_WARN(
                get_logger(),
                "Restamping %s -> %s. The scan keeps the content it had when the driver stamped "
                "it; only the label moves. The IMU is not moved, so FAST-LIO will pair the scan "
                "with IMU samples from later than it was taken. Compare against the original "
                "topic before trusting the result.",
                in.c_str(), out.c_str());
        }
    }

private:
    RestampConfig readConfig()
    {
        RestampConfig config;
        mode_                  = parseMode(declare_parameter<std::string>("mode", "auto"));
        config.mode            = mode_;
        config.fixed_offset_s  = declare_parameter<double>("fixed_offset_s", 0.0);
        config.window_s        = declare_parameter<double>("window_s", 10.0);
        config.max_offset_s    = declare_parameter<double>("max_offset_s", 10.0);
        config.max_slew_s      = declare_parameter<double>("max_slew_ms", 5.0) / 1000.0;
        return config;
    }

    void onScan(livox_ros_driver2::msg::CustomMsg::UniquePtr msg)
    {
        const std::int64_t now_ns = clock_.now().nanoseconds();
        const std::int64_t old_ns = stampNs(msg->header.stamp);
        const std::int64_t new_ns = policy_.restamp(old_ns, now_ns);

        if (new_ns != old_ns)
        {
            msg->header.stamp.sec     = static_cast<std::int32_t>(new_ns / 1000000000LL);
            msg->header.stamp.nanosec = static_cast<std::uint32_t>(new_ns % 1000000000LL);
            if (shift_timebase_)
            {
                msg->timebase = static_cast<std::uint64_t>(
                    static_cast<std::int64_t>(msg->timebase) + (new_ns - old_ns));
            }
        }
        ++scans_;
        pub_->publish(std::move(msg));
    }

    void report()
    {
        if (scans_ == 0)
        {
            RCLCPP_WARN(get_logger(), "No scans yet on the input topic.");
            return;
        }
        if (policy_.saturated())
        {
            RCLCPP_ERROR(
                get_logger(),
                "Lag %.3f s exceeds max_offset_s; not applied. A stamp this old means the "
                "clocks disagree, which a shift would hide.",
                policy_.windowMinLagS());
        }
        const std::string imu_text = have_imu_ ? std::to_string(imu_lag_s_) + " s" : "n/a";
        RCLCPP_INFO(
            get_logger(),
            "scan lag now %.3f s, window min %.3f s, offset applied %.3f s | imu lag %s | "
            "scans %lu, stamps pushed to stay increasing %lu",
            policy_.lastLagS(), policy_.windowMinLagS(), policy_.offsetS(), imu_text.c_str(),
            static_cast<unsigned long>(scans_), static_cast<unsigned long>(policy_.guardHits()));
    }

    rclcpp::Clock clock_;
    RestampMode   mode_ = RestampMode::kAuto;
    LidarRestamp  policy_;
    bool          shift_timebase_ = true;

    std::uint64_t scans_    = 0;
    double        imu_lag_s_ = 0.0;
    bool          have_imu_  = false;

    rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr    pub_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr             imu_sub_;
    rclcpp::TimerBase::SharedPtr                                       log_timer_;
};

}  // namespace g1_state_estimation

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<g1_state_estimation::LivoxRestamp>());
    rclcpp::shutdown();
    return 0;
}
