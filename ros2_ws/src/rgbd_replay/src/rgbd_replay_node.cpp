#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/header.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>

#include <chrono>
#include <fstream>
#include <vector>
#include <string>
#include <limits>
#include <cmath>
#include <stdexcept>
#include <memory>

using namespace std::chrono_literals;

struct RGBDFrame
{
    double rgb_time;
    std::string rgb_path;

    double depth_time;
    std::string depth_path;
};

class RGBDReplayNode : public rclcpp::Node
{
public:

    RGBDReplayNode() : Node("rgbd_replay")
    {
        // 1. 读取路径参数
        dataset_ = declare_parameter<std::string>(
            "dataset_dir", "");

        std::string association_file =
            declare_parameter<std::string>(
                "association_file", "");

        // 2. 读取关联结果
        std::ifstream file(association_file);

        RGBDFrame frame;

        while (file >> frame.rgb_time
                    >> frame.rgb_path
                    >> frame.depth_time
                    >> frame.depth_path)
        {
            frames_.push_back(frame);
        }

        if (frames_.empty())
        {
            throw std::runtime_error(
                "No RGB-D frames loaded!");
        }

        // 3. 创建发布者
        rgb_pub_ = create_publisher<
            sensor_msgs::msg::Image>(
                "/rgbd/rgb/image", 10);

        depth_pub_ = create_publisher<
            sensor_msgs::msg::Image>(
                "/rgbd/depth/image", 10);

        info_pub_ = create_publisher<
            sensor_msgs::msg::CameraInfo>(
                "/rgbd/camera_info", 10);

        // 4. 设置相机内参
        info_.width = 640;
        info_.height = 480;

        info_.distortion_model = "plumb_bob";

        info_.d = {0, 0, 0, 0, 0};

        info_.k = {
            525.0, 0, 319.5,
            0, 525.0, 239.5,
            0, 0, 1
        };

        info_.r = {
            1, 0, 0,
            0, 1, 0,
            0, 0, 1
        };

        info_.p = {
            525.0, 0, 319.5, 0,
            0, 525.0, 239.5, 0,
            0, 0, 1, 0
        };

        // 5. 创建定时器：5 Hz
        timer_ = create_wall_timer(
            200ms,
            [this]() { publish_frame(); });

        RCLCPP_INFO(
            get_logger(),
            "Loaded %zu RGB-D frames",
            frames_.size()
        );
    }

private:

    void publish_frame()
    {
        if (index_ >= frames_.size())
        {
            timer_->cancel();

            RCLCPP_INFO(
                get_logger(),
                "Dataset replay finished!");

            return;
        }

        const auto& frame = frames_[index_];

        // 6. OpenCV读取图像
        cv::Mat rgb = cv::imread(
            dataset_ + "/" + frame.rgb_path,
            cv::IMREAD_COLOR
        );

        cv::Mat depth = cv::imread(
            dataset_ + "/" + frame.depth_path,
            cv::IMREAD_UNCHANGED
        );

        if (rgb.empty() ||
            depth.empty() ||
            depth.type() != CV_16UC1 ||
            rgb.size() != depth.size() ||
            rgb.cols != 640 ||
            rgb.rows != 480)
        {
            RCLCPP_ERROR(
                get_logger(),
                "Invalid image at frame %zu",
                index_);

            timer_->cancel();
            return;
        }

        // 7. 深度转换为米
        cv::Mat depth_m;

        depth.convertTo(
            depth_m,
            CV_32FC1,
            1.0 / 5000.0
        );

        depth_m.setTo(
            std::numeric_limits<float>::quiet_NaN(),
            depth == 0
        );

        // 8. 设置统一时间戳和坐标系
        std_msgs::msg::Header header;

        header.stamp = rclcpp::Time(
            static_cast<int64_t>(
                std::llround(frame.rgb_time * 1e9)
            )
        );

        header.frame_id = "camera_optical_frame";

        // 9. OpenCV图像转ROS消息
        auto rgb_msg = cv_bridge::CvImage(
            header, "bgr8", rgb
        ).toImageMsg();

        auto depth_msg = cv_bridge::CvImage(
            header, "32FC1", depth_m
        ).toImageMsg();

        info_.header = header;

        // 10. 发布消息
        rgb_pub_->publish(*rgb_msg);
        depth_pub_->publish(*depth_msg);
        info_pub_->publish(info_);

        if (index_ % 20 == 0)
        {
            RCLCPP_INFO(
                get_logger(),
                "Published frame %zu / %zu",
                index_ + 1,
                frames_.size()
            );
        }

        index_++;
    }

    std::string dataset_;

    std::vector<RGBDFrame> frames_;

    size_t index_ = 0;

    sensor_msgs::msg::CameraInfo info_;

    rclcpp::Publisher<
        sensor_msgs::msg::Image>::SharedPtr rgb_pub_;

    rclcpp::Publisher<
        sensor_msgs::msg::Image>::SharedPtr depth_pub_;

    rclcpp::Publisher<
        sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<RGBDReplayNode>()
    );

    rclcpp::shutdown();

    return 0;
}

