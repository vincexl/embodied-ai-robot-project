// lidar_node: a ROS 2 driver for Slamtec RPLIDARs, built on the Slamtec SDK.
// Publishes sensor_msgs/LaserScan on /scan; services /start_motor and /stop_motor.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

using namespace sl;
using std_srvs::srv::Trigger;

class LidarNode : public rclcpp::Node
{

public:
    LidarNode() : Node("lidar_node")
    {
        const auto channel_type = declare_parameter<std::string>("channel_type", "tcp");
        if (channel_type != "tcp" && channel_type != "serial") {
            throw std::invalid_argument(
                "channel_type must be 'tcp' or 'serial', got '" + channel_type + "'");
        }
        serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
        serial_baudrate_ = declare_parameter<std::int64_t>("serial_baudrate", 460800);
        tcp_ip_ = declare_parameter<std::string>("tcp_ip", "10.0.0.181");
        tcp_port_ = declare_parameter<std::int64_t>("tcp_port", 20108);
        frame_id_ = declare_parameter<std::string>("frame_id", "laser");
        scan_mode_ = declare_parameter<std::string>("scan_mode", "Standard");
        num_bins_ = declare_parameter<std::int64_t>("num_bins", 720);
        // Returns closer than this are dropped, not published. On the car, set it just past
        // the car's own parts the lidar can see (Nov 8: 5-7 cm behind-left), so they cannot
        // hide the walls behind them or pull scan matching towards "no movement".
        range_min_ = static_cast<float>(declare_parameter<double>("range_min", 0.05));
        if (range_min_ < 0.0f) {
            throw std::invalid_argument("range_min cannot be negative");
        }
        // One-way Wi-Fi delay from the lidar to this PC, measured separately. The SDK
        // corrects for the sensor's own delays but not for the link.
        // dynamic_typing lets "link_delay_ms:=4" (an integer) work as well as "4.0".
        rcl_interfaces::msg::ParameterDescriptor delay_desc;
        delay_desc.dynamic_typing = true;
        const rclcpp::ParameterValue delay =
            declare_parameter("link_delay_ms", rclcpp::ParameterValue(0.0), delay_desc);
        const double link_delay_ms = (delay.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
            ? static_cast<double>(delay.get<std::int64_t>())
            : delay.get<double>();
        if (link_delay_ms < 0.0) {
            throw std::invalid_argument("link_delay_ms cannot be negative, got " + std::to_string(link_delay_ms));
        }
        link_delay_us_ = static_cast<sl_u64>(link_delay_ms * 1000.0);
        if (num_bins_ < 1) {
            throw std::invalid_argument("num_bins must be at least 1, got " + std::to_string(num_bins_));
        }

        // --- Step 05: driver + channel, connect, then prove the lidar answers ----
        auto driver = createLidarDriver();
        if (!driver) {
            throw std::runtime_error("could not create the lidar driver");
        }
        drv_ = *driver;

        IChannel *channel = nullptr;
        if (channel_type == "tcp") {
            RCLCPP_INFO(get_logger(), "Connecting over TCP to %s:%d", tcp_ip_.c_str(), tcp_port_);
            channel = *createTcpChannel(tcp_ip_, tcp_port_);
        } else {
            RCLCPP_INFO(get_logger(), "Connecting over serial to %s at %d", serial_port_.c_str(), serial_baudrate_);
            channel = *createSerialPortChannel(serial_port_, serial_baudrate_);
        }
        if (SL_IS_FAIL(drv_->connect(channel))) {
            throw std::runtime_error("could not open the " + channel_type + " channel");
        }

        sl_lidar_response_device_info_t info;
        if (SL_IS_FAIL(drv_->getDeviceInfo(info))) {
            throw std::runtime_error("could not get device info; check ip address, wiring, power polarity, and TX/RX connections.");
        }
        RCLCPP_INFO(get_logger(), "Lidar model 0x%02X, firmware version %d.%02d, hardware %d",
                    info.model, info.firmware_version >> 8, info.firmware_version & 0xFF,
                    info.hardware_version);

        sl_lidar_response_device_health_t health;
        if (SL_IS_FAIL(drv_->getHealth(health))) {
            throw std::runtime_error("lidar did not answer GET_HEALTH");
        }
        if (health.status == SL_LIDAR_STATUS_WARNING) {
            RCLCPP_WARN(get_logger(), "Lidar health WARNING (error code 0x%04X); continuing...", health.error_code);
        } else if (health.status != SL_LIDAR_STATUS_OK) {   // ERROR, or a status this code does not know
            throw std::runtime_error("lidar health ERROR (error code " + std::to_string(health.error_code) + "); power-cycle the lidar and restart the node.");
        }

        // --- Step 06: publisher and the two Trigger services ---------------------
        scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
        start_srv_ = create_service<Trigger>("start_motor",
            [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
                res->success = start_scanning();
                res->message = res->success ? "scanning" : "could not start the scan; see the node's log";
            });
        stop_srv_ = create_service<Trigger>("stop_motor",
            [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
                res->success = stop_scanning();
                res->message = res->success ? "scanning stopped" : "could not stop the scan; see the node's log";
            });
        // --- Step 07: start scanning, then start the worker thread ---------------
        if (!start_scanning()) {
            throw std::runtime_error("could not start scanning");
        }
        worker_ = std::thread([this] { scan_loop(); });
    }

    ~LidarNode() override
    {
        running_ = false;
        if (worker_.joinable()) {
            worker_.join();
        }
        stop_scanning();
        delete drv_;
    }

private:
    bool start_scanning()
    {
        drv_->setMotorSpeed();
        LidarScanMode mode;
        sl_result result;
        if (scan_mode_.empty()) {
            result = drv_->startScan(false, true, 0, &mode);
        } else {
            std::vector<LidarScanMode> modes;
            if (SL_IS_FAIL(drv_->getAllSupportedScanModes(modes))) {
                RCLCPP_ERROR(get_logger(), "Could not read the lidar's list of scan modes");
                return false;
            }
            const auto it = std::find_if(modes.begin(), modes.end(), [this](const LidarScanMode &m) { return scan_mode_ == m.scan_mode; });
            if (it == modes.end()) {
                // tell user which modes exist, then give up
                std::string available_modes;
                for (const auto &m : modes) {
                    available_modes += std::string(m.scan_mode) + " ";
                }
                RCLCPP_ERROR(get_logger(), "requested scan mode '%s' is not supported. Available modes: %s", scan_mode_.c_str(), available_modes.c_str());
                return false;
            }
            result = drv_->startScanExpress(false, it->id, 0, &mode);
        }
        if (SL_IS_FAIL(result)) {
            return false;
        }
        range_max_ = mode.max_distance;
        RCLCPP_INFO(get_logger(), "Scan mode %s: %.1f kHz, max range %.1f m",
                    mode.scan_mode, 1000.0 / mode.us_per_sample, mode.max_distance);
        scanning_ = true;
        return true;
    }

    bool stop_scanning()
    {
        scanning_ = false;

        bool ok = true;
        if (SL_IS_FAIL(drv_->stop())) {
            RCLCPP_WARN(get_logger(), "Lidar did not accept STOP");
            ok = false;
        }
        if (SL_IS_FAIL(drv_->setMotorSpeed(0))) {
            RCLCPP_WARN(get_logger(), "Could not stop the lidar motor");
            ok = false;
        }

        return ok;
    }

    void scan_loop()
    {
        std::vector<sl_lidar_response_measurement_node_hq_t> nodes(8192);   // the SDK's own maximum
        const int max_failures = 5;          // about 10 s: each failed grab waits 2 s
        int failures = 0;
        sl_u64 last_begin_us = 0;            // previous rotation's first sample, steady clock
        bool have_last_stamp = false;        // no previous rotation yet

        while (running_ && rclcpp::ok()) {
            if (!scanning_) {                // motor stopped by the service: nothing to read
                have_last_stamp = false;     // the gap must not count as one rotation
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }

            size_t count = nodes.size();     // reset before every grab
            sl_u64 begin_us = 0;             // SDK: when the rotation's first sample was measured
            if (SL_IS_FAIL(drv_->grabScanDataHqWithTimeStamp(nodes.data(), count, begin_us))) {
                ++failures;
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No scan from the lidar");
                if (failures >= max_failures) {
                    RCLCPP_ERROR(get_logger(),
                                 "No scan for %d grabs in a row (about %d s); link lost, shutting down",
                                 failures, failures * 2);
                    rclcpp::shutdown();      // makes spin() in main return
                    return;
                }
                continue;
            }
            failures = 0;

            drv_->ascendScanData(nodes.data(), count);

            // Time stamp = when the rotation's FIRST sample was measured, as LaserScan defines it.
            // The old stamp (the moment the grab returned) was the bytes' arrival time: one
            // rotation (~100 ms) plus the Wi-Fi and decoding delay after the first sample.
            //
            // begin_us is on the SDK's clock (CLOCK_MONOTONIC), which has a different zero than
            // ROS time. So measure how long ago it was on that clock, then go back that far
            // from now() on the ROS clock. Read both clocks back to back.
            //
            // A rotation still spans ~100 ms while the car moves, and slam_toolbox does not
            // correct for that: at 0.3 m/s the last samples were taken up to 3 cm further on
            // than the stamp says. No single stamp removes that smear; drive slowly in E5.
            const rclcpp::Time ros_now = now();
            const sl_u64 steady_us = steady_now_us();
            const sl_u64 age_us = (steady_us > begin_us ? steady_us - begin_us : 0) + link_delay_us_;
            const rclcpp::Time stamp =
                ros_now - rclcpp::Duration::from_nanoseconds(static_cast<int64_t>(age_us) * 1000);

            // scan_time from two rotation starts on the lidar's own timeline: steadier than
            // differences of now(), which also include when this loop happened to wake up.
            const double scan_time = have_last_stamp ? (begin_us - last_begin_us) * 1e-6 : 0.0;
            publish(nodes.data(), count, stamp, scan_time);
            last_begin_us = begin_us;
            have_last_stamp = true;
        }
    }

    void publish(const sl_lidar_response_measurement_node_hq_t *nodes, size_t count,
                 const rclcpp::Time &stamp, double scan_time)
    {
        sensor_msgs::msg::LaserScan scan;
        scan.header.stamp = stamp;
        scan.header.frame_id = frame_id_;
        scan.angle_increment = 2.0 * M_PI / num_bins_;
        scan.angle_min = -M_PI;
        scan.angle_max = -M_PI + (num_bins_ - 1) * scan.angle_increment;
        scan.scan_time = scan_time;
        scan.time_increment = scan_time / num_bins_;
        scan.range_min = range_min_;
        scan.range_max = range_max_;
        scan.ranges.assign(num_bins_, std::numeric_limits<float>::infinity());
        scan.intensities.assign(num_bins_, 0.0f);

        for (size_t i = 0; i < count; ++i) {
            if (nodes[i].dist_mm_q2 == 0) {
                continue;                                   // 0 = no return (step 03)
            }
            const double lidar_deg = nodes[i].angle_z_q14 * 90.0 / 16384.0;
            const float range_m = nodes[i].dist_mm_q2 / 4.0f / 1000.0f;
            if (range_m < range_min_) {
                continue;                                   // e.g. the car's own body
            }
            const double ros_angle = -lidar_deg * M_PI / 180.0;   // arrow forward (step 03)
            int bin = static_cast<int>(std::floor((ros_angle - scan.angle_min) / scan.angle_increment));
            // ros_angle runs from 0 down to almost -2*pi, so bin runs from about -N/2 to N/2.
            // Angles go round in a circle: wrap the index (step 03's "mod N"), do not clamp it.
            // The extra "+ num_bins_" makes C++'s % positive for negative bins.
            bin = ((bin % num_bins_) + num_bins_) % num_bins_;
            // Keep the nearest return in each beam: an obstacle check must not miss it.
            if (range_m < scan.ranges[bin]) {
                scan.ranges[bin] = range_m;
                scan.intensities[bin] = static_cast<float>(nodes[i].quality >> 2);
            }
        }
        scan_pub_->publish(scan);
    }

    // Same clock as the SDK's timestamps: on Linux, steady_clock is CLOCK_MONOTONIC.
    static sl_u64 steady_now_us()
    {
        return std::chrono::duration_cast<std::chrono::microseconds>(
                   std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    ILidarDriver *drv_ = nullptr;
    sl_u64 link_delay_us_ = 0;              // Wi-Fi delay to subtract, from link_delay_ms
    std::string serial_port_;
    int serial_baudrate_ = 460800;
    std::string tcp_ip_;
    int tcp_port_ = 0;
    std::string frame_id_;
    std::string scan_mode_;
    int num_bins_ = 0;
    float range_min_ = 0.05f;               // from the range_min parameter
    float range_max_ = 12.0f;               // replaced by the mode's max_distance
    std::atomic<bool> running_{true};       // read by the worker, written by the destructor
    std::atomic<bool> scanning_{false};     // written by the services
    std::thread worker_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
    rclcpp::Service<Trigger>::SharedPtr start_srv_;
    rclcpp::Service<Trigger>::SharedPtr stop_srv_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int status = 0;
    try {
        rclcpp::spin(std::make_shared<LidarNode>());
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("lidar_node"), "%s", e.what());
        status = 1;
    }
    rclcpp::shutdown();
    return status;
}
