// ROS 2 node that reads an RPLiDAR A1M8 through the Slamtec RPLiDAR SDK and
// publishes the closest point it sees.
//
// Publishes:
//   /closest_point (geometry_msgs/PointStamped), in metres, in frame `frame_id`.
//     The RPLiDAR measures angles clockwise; they are converted here to the ROS
//     convention (counter-clockwise, x forward along the lidar's 0 deg mark).
//
// Parameters:
//   serial_port  (string, default /dev/ttyUSB0)
//   baudrate     (int,    default 115200, the A1M8's baud rate)
//   frame_id     (string, default "laser")
//   publish_rate (double, default 1.0 Hz)
//   min_range    (double, default 0.4 m) points closer than this are ignored
//
// Run: ros2 run closest_point closest_point_node
//      ros2 run closest_point closest_point_node --ros-args -p serial_port:=/dev/ttyUSB1

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

using namespace sl;
using namespace std::chrono_literals;

class ClosestPointNode : public rclcpp::Node
{
public:
    ClosestPointNode() : Node("closest_point")
    {
        port_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
        baud_ = static_cast<sl_u32>(declare_parameter<int>("baudrate", 115200));
        frame_id_ = declare_parameter<std::string>("frame_id", "laser");
        double rate = declare_parameter<double>("publish_rate", 1.0);
        if (rate <= 0.0)
            throw std::invalid_argument("publish_rate must be > 0");
        min_range_mm_ = static_cast<float>(declare_parameter<double>("min_range", 0.4) * 1000.0);

        connect_lidar();

        pub_ = create_publisher<geometry_msgs::msg::PointStamped>("closest_point", 10);
        scan_thread_ = std::thread(&ClosestPointNode::scan_loop, this);
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                                   std::bind(&ClosestPointNode::publish, this));
    }

    ~ClosestPointNode() override
    {
        running_ = false;
        if (scan_thread_.joinable())
            scan_thread_.join();
        if (drv_) {
            drv_->stop();
            drv_->setMotorSpeed(0);
            delete drv_;
        }
        delete channel_;
    }

private:
    void connect_lidar()
    {
        drv_ = *createLidarDriver();
        if (!drv_)
            throw std::runtime_error("Failed to create lidar driver");

        channel_ = *createSerialPortChannel(port_, baud_);
        // connect() can succeed even if the port is missing, so confirm the
        // lidar actually answers before talking to it further.
        sl_lidar_response_device_info_t info;
        if (!channel_ || SL_IS_FAIL(drv_->connect(channel_)) ||
            SL_IS_FAIL(drv_->getDeviceInfo(info)))
            throw std::runtime_error("Cannot connect to lidar on " + port_ + " at " +
                                     std::to_string(baud_) + " baud");

        sl_lidar_response_device_health_t health;
        if (SL_IS_OK(drv_->getHealth(health)) && health.status == SL_LIDAR_STATUS_ERROR)
            throw std::runtime_error("Lidar reports an internal error (code " +
                                     std::to_string(health.error_code) + "); power-cycle it");

        drv_->setMotorSpeed();   // default speed
        drv_->startScan(0, 1);   // standard scan
        RCLCPP_INFO(get_logger(), "Scanning on %s at %u baud", port_.c_str(), baud_);
    }

    // Grabs scans continuously (grabScanDataHq blocks) and keeps the latest result.
    void scan_loop()
    {
        static sl_lidar_response_measurement_node_hq_t nodes[8192];
        while (running_ && rclcpp::ok()) {
            size_t count = sizeof(nodes) / sizeof(nodes[0]);
            if (SL_IS_FAIL(drv_->grabScanDataHq(nodes, count)))
                continue;

            float min_dist_mm = 0.0f;
            float min_angle_deg = 0.0f;
            for (size_t i = 0; i < count; ++i) {
                float dist_mm = nodes[i].dist_mm_q2 / 4.0f;
                // A distance of 0 (or quality 0) means no valid return at that angle;
                // also skip anything closer than min_range.
                if (dist_mm <= 0.0f || nodes[i].quality == 0 || dist_mm < min_range_mm_)
                    continue;
                if (min_dist_mm == 0.0f || dist_mm < min_dist_mm) {
                    min_dist_mm = dist_mm;
                    min_angle_deg = nodes[i].angle_z_q14 * 90.0f / 16384.0f;
                }
            }

            std::lock_guard<std::mutex> lock(mutex_);
            min_dist_mm_ = min_dist_mm;
            min_angle_deg_ = min_angle_deg;
            have_scan_ = true;
        }
    }

    void publish()
    {
        float dist_mm, angle_deg;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!have_scan_)
                return;
            dist_mm = min_dist_mm_;
            angle_deg = min_angle_deg_;
        }

        if (dist_mm <= 0.0f) {
            RCLCPP_INFO(get_logger(), "No valid points beyond %.0f mm in this scan", min_range_mm_);
            return;
        }

        RCLCPP_INFO(get_logger(), "Closest point: angle = %7.2f deg, distance = %8.1f mm",
                    angle_deg, dist_mm);

        // Lidar angle is clockwise; ROS uses counter-clockwise.
        double theta = -angle_deg * M_PI / 180.0;
        double r = dist_mm / 1000.0;
        geometry_msgs::msg::PointStamped msg;
        msg.header.stamp = now();
        msg.header.frame_id = frame_id_;
        msg.point.x = r * std::cos(theta);
        msg.point.y = r * std::sin(theta);
        msg.point.z = 0.0;
        pub_->publish(msg);
    }

    std::string port_;
    sl_u32 baud_;
    std::string frame_id_;
    float min_range_mm_;

    ILidarDriver *drv_ = nullptr;
    IChannel *channel_ = nullptr;

    std::thread scan_thread_;
    std::atomic<bool> running_{true};
    std::mutex mutex_;
    float min_dist_mm_ = 0.0f;
    float min_angle_deg_ = 0.0f;
    bool have_scan_ = false;

    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    int ret = 0;
    try {
        rclcpp::spin(std::make_shared<ClosestPointNode>());
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("closest_point"), "%s", e.what());
        ret = 1;
    }
    rclcpp::shutdown();
    return ret;
}
