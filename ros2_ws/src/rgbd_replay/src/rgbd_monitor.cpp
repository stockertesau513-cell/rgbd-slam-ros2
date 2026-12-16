#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <chrono>
#include <memory>

using namespace std::chrono_literals;

class RGBDMonitor : public rclcpp::Node
{
public:

    RGBDMonitor() : Node("rgbd_monitor")
    {
        // 1. 设置QoS参数
        bool reliable =
            declare_parameter<bool>("reliable", true);

        rclcpp::QoS qos(10);

        if (reliable)
            qos.reliable();
        else
            qos.best_effort();

        // 2. 订阅RGB图像
        rgb_sub_ = create_subscription<
            sensor_msgs::msg::Image>(
                "/rgbd/rgb/image",
                qos,
                [this](
                    sensor_msgs::msg::Image::ConstSharedPtr)
                {
                    rgb_count_++;
                });

        // 3. 订阅Depth图像
        depth_sub_ = create_subscription<
            sensor_msgs::msg::Image>(
                "/rgbd/depth/image",
                qos,
                [this](
                    sensor_msgs::msg::Image::ConstSharedPtr)
                {
                    depth_count_++;
                });

        // 4. 订阅CameraInfo
        info_sub_ = create_subscription<
            sensor_msgs::msg::CameraInfo>(
                "/rgbd/camera_info",
                qos,
                [this](
                    sensor_msgs::msg::CameraInfo::ConstSharedPtr)
                {
                    info_count_++;
                });

        last_time_ = std::chrono::steady_clock::now();

        // 5. 每10秒输出一次统计结果
        timer_ = create_wall_timer(
            10s,
            [this]() { report(); });

        RCLCPP_INFO(
            get_logger(),
            "Monitor started. QoS: %s",
            reliable ? "Reliable" : "Best Effort"
        );
    }

private:

    void report()
    {
        auto now = std::chrono::steady_clock::now();

        double elapsed =
            std::chrono::duration<double>(
                now - last_time_).count();

        RCLCPP_INFO(
            get_logger(),
            "RGB: %.3f Hz | Depth: %.3f Hz | Info: %.3f Hz",
            rgb_count_ / elapsed,
            depth_count_ / elapsed,
            info_count_ / elapsed
        );

        RCLCPP_INFO(
            get_logger(),
            "Received: RGB=%zu Depth=%zu Info=%zu",
            rgb_count_,
            depth_count_,
            info_count_
        );

        rgb_count_ = 0;
        depth_count_ = 0;
        info_count_ = 0;

        last_time_ = now;
    }

    size_t rgb_count_ = 0;
    size_t depth_count_ = 0;
    size_t info_count_ = 0;

    std::chrono::steady_clock::time_point last_time_;

    rclcpp::Subscription<
        sensor_msgs::msg::Image>::SharedPtr rgb_sub_;

    rclcpp::Subscription<
        sensor_msgs::msg::Image>::SharedPtr depth_sub_;

    rclcpp::Subscription<
        sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<RGBDMonitor>()
    );

    rclcpp::shutdown();

    return 0;
}
