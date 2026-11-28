#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "hik_camera/hik_camera_driver.hpp"

namespace srm_radar
{
    /* ----------------海康工业相机 ROS2 取流发布节点---------------- */
    class HikCameraNode : public rclcpp::Node
    {
    public:
        HikCameraNode() : Node("hik_camera_node")
        {
            /* ----------------声明并读取相机与话题参数---------------- */
            cfg_.camera_sn = this->declare_parameter<std::string>("camera_sn", "DA8419510");
            topic_name_ = this->declare_parameter<std::string>("topic_name", "camera1/image");
            frame_id_ = this->declare_parameter<std::string>("frame_id", "camera_optical_frame");
            cfg_.apply_camera_params = this->declare_parameter<bool>("apply_camera_params", true);
            cfg_.mfs_path = this->declare_parameter<std::string>("mfs_path", "");
            cfg_.auto_exposure = this->declare_parameter<bool>("auto_exposure", false);
            cfg_.exposure_us = this->declare_parameter<double>("exposure_us", 8000.0);
            cfg_.auto_gain = this->declare_parameter<bool>("auto_gain", false);
            cfg_.gain_db = this->declare_parameter<double>("gain_db", 6.0);
            cfg_.auto_wb = this->declare_parameter<bool>("auto_wb", true);
            cfg_.fps_enable = this->declare_parameter<bool>("fps_enable", true);
            cfg_.fps = this->declare_parameter<double>("fps", 30.0);

            /* ----------------以 SensorDataQoS 创建图像发布者---------------- */
            image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
                topic_name_, rclcpp::SensorDataQoS());

            RCLCPP_INFO(
                this->get_logger(),
                "HikCameraNode started: sn=%s topic=%s apply_params=%d fps=%.1f exp_us=%.1f",
                cfg_.camera_sn.c_str(), topic_name_.c_str(),
                static_cast<int>(cfg_.apply_camera_params), cfg_.fps, cfg_.exposure_us);

            /* ----------------启动后台独立取流线程---------------- */
            running_.store(true);
            grab_thread_ = std::thread([this]() { grab_loop(); });
        }

        ~HikCameraNode() override
        {
            running_.store(false);
            if (grab_thread_.joinable())
            {
                grab_thread_.join();
            }
            driver_.close_camera();
        }

    private:
        /* ----------------可中断休眠，确保 Ctrl+C 在 100ms 内响应---------------- */
        void sleep_interruptible_ms(int total_ms) const
        {
            int elapsed = 0;
            while (elapsed < total_ms && running_.load() && rclcpp::ok())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                elapsed += 100;
            }
        }

        /* ----------------后台取流、发布与断线自动重连主循环---------------- */
        void grab_loop()
        {
            cv::Mat frame_bgr;
            int fail_count = 0;
            int stat_frames = 0;
            auto stat_t0 = std::chrono::steady_clock::now();

            while (running_.load() && rclcpp::ok())
            {
                /* ----------------未打开时每秒尝试重连一次---------------- */
                if (driver_.is_open() == false)
                {
                    std::string info;
                    if (driver_.open_camera(cfg_, info))
                    {
                        RCLCPP_INFO(this->get_logger(), "%s", info.c_str());
                        fail_count = 0;
                        stat_frames = 0;
                        stat_t0 = std::chrono::steady_clock::now();
                    }
                    else
                    {
                        RCLCPP_WARN_THROTTLE(
                            this->get_logger(), *this->get_clock(), 3000,
                            "Waiting for camera: %s", info.c_str());
                        sleep_interruptible_ms(1000);
                    }
                    continue;
                }

                /* ----------------阻塞取帧并发布 BGR8 图像话题---------------- */
                if (driver_.grab_bgr(frame_bgr, 500))
                {
                    fail_count = 0;

                    std_msgs::msg::Header header;
                    header.stamp = this->now();
                    header.frame_id = frame_id_;
                    auto msg = cv_bridge::CvImage(header, "bgr8", frame_bgr).toImageMsg();
                    image_pub_->publish(*msg);

                    ++stat_frames;
                    auto now = std::chrono::steady_clock::now();
                    double sec = std::chrono::duration<double>(now - stat_t0).count();
                    if (sec >= 5.0)
                    {
                        RCLCPP_INFO(
                            this->get_logger(),
                            "Streaming %dx%d @ %.1f fps on %s",
                            frame_bgr.cols, frame_bgr.rows, stat_frames / sec, topic_name_.c_str());
                        stat_frames = 0;
                        stat_t0 = now;
                    }
                }
                else
                {
                    ++fail_count;
                    if (fail_count >= 5 || driver_.is_connected() == false)
                    {
                        RCLCPP_WARN(this->get_logger(), "Camera stream interrupted, reconnecting...");
                        driver_.close_camera();
                        fail_count = 0;
                        sleep_interruptible_ms(1000);
                    }
                }
            }
        }

        CameraConfig cfg_;
        std::string topic_name_;
        std::string frame_id_;
        HikCameraDriver driver_;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
        std::atomic<bool> running_{false};
        std::thread grab_thread_;
    };
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<srm_radar::HikCameraNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
