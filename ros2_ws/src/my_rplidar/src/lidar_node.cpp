// lidar_node: a ROS 2 driver for Slamtec RPLIDARs, built on the Slamtec SDK.
// Publishes sensor_msgs/LaserScan on /scan; services /start_motor and /stop_motor.
#include <atomic>
#include <cmath>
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
        const auto channel_type_ = declare_parameter<std::string>("channel_type", "tcp");
        if (channel_type_ != "tcp" && channel_type_ != "serial") {
            throw std::invalid_argument(
                "channel_type must be 'tcp' or 'serial', got '" + channel_type_ + "'");
        }
        serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
        serial_baudrate_ = declare_parameter<std::int64_t>("serial_baudrate", 460800);
        tcp_ip_ = declare_parameter<std::string>("tcp_ip", "10.0.0.181");
        tcp_port_ = declare_parameter<std::int64_t>("tcp_port", 20108);
        frame_id_ = declare_parameter<std::string>("frame_id", "laser");
        scan_mode_ = declare_parameter<std::string>("scan_mode", "Standard");
        num_bins_ = declare_parameter<std::int64_t>("num_bins", 720);

        // TODO (step 05): driver + channel, connect, then prove the lidar answers.
        //                 What should the constructor do when it does not?
        auto driver = createLidarDriver();
        if (!driver) {
            throw std::runtime_error("could not create the lidar driver");
        }
        drv_ = *driver;

        IChannel *channel = nullptr;
        if (channel_type_ == "tcp") {
            RCLCPP_INFO(get_logger(), "Connecting over TCP to %s:%d", tcp_ip_.c_str(), tcp_port_);
            channel = *createTcpChannel(tcp_ip_, tcp_port_);
        } else {
            RCLCPP_INFO(get_logger(), "Connecting over serial to %s at %d", serial_port_.c_str(), serial_baudrate_);
            channel = *createSerialPortChannel(serial_port_, serial_baudrate_);
        }
        if (SL_IS_FAIL(drv_->connect(channel))) {
            throw std::runtime_error("could not open the " + channel_type_ + " channel");
        }

        sl_lidar_response_device_info_t info;
        if (SL_IS_FAIL(drv_->getDeviceInfo(info))) {
            throw std::runtime_error("could not get device info; check ip address, wiring, power polarity, and TX/RX connections.");
        }
        RCLCPP_INFO(get_logger(), "Lidar model 0x%02X, firmware  version %d.%02d, hardware %d",
                    info.model, info.firmware_version >> 8, info.firmware_version & 0xFF,
                    info.hardware_version);

        sl_lidar_response_device_health_t health;
        if (SL_IS_FAIL(drv_->getHealth(health))) {
            throw std::runtime_error("lidar did not answer GET_HEALTH");
        }
        if (health.status == SL_LIDAR_STATUS_WARNING) {
            RCLCPP_WARN(get_logger(), "Lidar health WARNING (error code 0x%04X); continuing...", health.error_code);
        } else if (health.status == SL_LIDAR_STATUS_ERROR) {
            throw std::runtime_error("lidar health ERROR (error code " + std::to_string(health.error_code) + "); power-cycle the lidar and restart the node.");
        }

        // TODO (step 06): publisher and the two Trigger services.
        scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
        start_srv_ = create_service<Trigger>("start_motor",
            [this](const Trigger::Request::SharedPtr req, const Trigger::Response::SharedPtr res) {
                res->success = start_scanning();
                res->message = res->success ? "scanning" : "could not start the scan; see the node's log";
            });
        stop_srv_ = create_service<Trigger>("stop_motor",
            [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
                res->success = stop_scanning();
                res->message = res->success ? "scanning stopped" : "could not stop the scan; see the node's log";
            });
        // TODO (step 07): start scanning, then start the worker thread.
    }

    ~LidarNode() override
    {
        // TODO (step 07): in which order do you stop the thread, stop the lidar
        //                 and delete the driver? What breaks in the other orders?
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
            drv_->getAllSupportedScanModes(modes);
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
    void scan_loop();        // TODO (step 07): grab, sort, publish, until told to stop
    void publish(const sl_lidar_response_measurement_node_hq_t *nodes, size_t count,
                 const rclcpp::Time &stamp, double scan_time);   // TODO (step 08)

    ILidarDriver *drv_ = nullptr;
    std::string serial_port_;
    int serial_baudrate_ = 460800;
    std::string tcp_ip_;
    int tcp_port_ = 0;
    std::string frame_id_;
    std::string scan_mode_;
    int num_bins_ = 0;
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
