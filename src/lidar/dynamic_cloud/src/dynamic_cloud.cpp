#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "dynamic_cloud/voxel_mask.hpp"

namespace srm_radar
{
    /* ----------------地面动态点云去背景节点---------------- */
    class DynamicCloudNode : public rclcpp::Node
    {
    public:
        explicit DynamicCloudNode(const rclcpp::NodeOptions& options)
            : Node("dynamic_cloud_node", options),
              tf_buffer_(this->get_clock()),
              tf_listener_(tf_buffer_)
        {
            load_params();

            /* ----------------加载静态场地点云并预构建三维定长数组背景掩膜---------------- */
            auto raw_map = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            if (pcl::io::loadPCDFile<pcl::PointXYZ>(map_path_, *raw_map) == -1 || raw_map->empty())
            {
                RCLCPP_ERROR(this->get_logger(), "Failed to load map PCD: %s", map_path_.c_str());
                return;
            }

            auto downsampled_map = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            pcl::VoxelGrid<pcl::PointXYZ> voxel;
            voxel.setLeafSize(map_voxel_size_, map_voxel_size_, map_voxel_size_);
            voxel.setInputCloud(raw_map);
            voxel.filter(*downsampled_map);

            voxel_mask_.build(
                *downsampled_map,
                mask_voxel_size_,
                clear_radius_,
                roi_x_min_,
                roi_x_max_,
                roi_y_min_,
                roi_y_max_,
                roi_z_min_,
                roi_z_max_);
            map_ready_ = true;

            RCLCPP_INFO(
                this->get_logger(),
                "DynamicCloud ready: map=%zu -> %zu pts, masked_voxels=%zu (grid=%.2fm, radius=%.2fm)",
                raw_map->size(),
                downsampled_map->size(),
                voxel_mask_.size(),
                mask_voxel_size_,
                clear_radius_);

            /* ----------------创建点云订阅与地面动态点云发布器---------------- */
            sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                "/livox/lidar", 10,
                std::bind(&DynamicCloudNode::on_cloud, this, std::placeholders::_1));

            pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/livox/lidar_dynamic", 10);
        }

    private:
        /* ----------------读取去背景与地面 ROI 参数---------------- */
        void load_params()
        {
            map_path_ = this->declare_parameter<std::string>("map_pcd_path", "/home/yy/map_2027/RM2027.pcd");
            map_frame_ = this->declare_parameter<std::string>("map_frame", "rm_frame");
            lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", "livox_frame");

            map_voxel_size_ = std::max(0.02f, static_cast<float>(this->declare_parameter<double>("map_voxel_size", 0.1)));
            mask_voxel_size_ = std::max(0.02f, static_cast<float>(this->declare_parameter<double>("mask_voxel_size", 0.05)));
            clear_radius_ = std::max(0.05f, static_cast<float>(this->declare_parameter<double>("clear_radius", 0.35)));
            accumulate_frames_ = std::max(1, static_cast<int>(this->declare_parameter<int>("accumulate_frames", 3)));

            roi_x_min_ = static_cast<float>(this->declare_parameter<double>("roi_x_min", 3.0));
            roi_x_max_ = static_cast<float>(this->declare_parameter<double>("roi_x_max", 28.0));
            roi_y_min_ = static_cast<float>(this->declare_parameter<double>("roi_y_min", 0.0));
            roi_y_max_ = static_cast<float>(this->declare_parameter<double>("roi_y_max", 15.0));
            roi_z_min_ = static_cast<float>(this->declare_parameter<double>("roi_z_min", 0.0));
            roi_z_max_ = static_cast<float>(this->declare_parameter<double>("roi_z_max", 1.4));

            enable_rm2026_cutout_ = this->declare_parameter<bool>("enable_rm2026_cutout", false);
        }

        /* ----------------RM2026 老赛场特定地形屏蔽区判定---------------- */
        static bool is_in_rm2026_cutout(float x, float y) noexcept
        {
            constexpr float kInvSqrt2 = 0.70710678f;
            constexpr float kSumHalf = 2.6f * kInvSqrt2;
            constexpr float kDiffHalf = 1.05f * kInvSqrt2;

            const bool in_corner_zone = (y > 0.0f && y < 5.0f && x > 25.0f);
            const float sum = x + y;
            const float diff = y - x;
            const bool in_diag_zone =
                (sum > (21.5f - kSumHalf) && sum < (21.5f + kSumHalf)) &&
                (diff > (-6.5f - kDiffHalf) && diff < (-6.5f + kDiffHalf));

            return in_corner_zone || in_diag_zone;
        }

        /* ----------------点云回调：坐标变换、ROI 裁剪、数组去背景与多帧滑动累积---------------- */
        void on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
        {
            if (map_ready_ == false)
            {
                return;
            }

            pcl::PointCloud<pcl::PointXYZ> raw_cloud;
            pcl::fromROSMsg(*msg, raw_cloud);
            if (raw_cloud.empty())
            {
                return;
            }

            std::string src_frame = msg->header.frame_id;
            if (src_frame.empty())
            {
                src_frame = lidar_frame_;
            }

            geometry_msgs::msg::TransformStamped tf_msg;
            try
            {
                tf_msg = tf_buffer_.lookupTransform(map_frame_, src_frame, tf2::TimePointZero);
            }
            catch (const tf2::TransformException& ex)
            {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), *this->get_clock(), 2000,
                    "Waiting for TF %s <- %s: %s",
                    map_frame_.c_str(), src_frame.c_str(), ex.what());
                return;
            }

            const Eigen::Vector3f trans(
                static_cast<float>(tf_msg.transform.translation.x),
                static_cast<float>(tf_msg.transform.translation.y),
                static_cast<float>(tf_msg.transform.translation.z));
            const Eigen::Quaternionf quat(
                static_cast<float>(tf_msg.transform.rotation.w),
                static_cast<float>(tf_msg.transform.rotation.x),
                static_cast<float>(tf_msg.transform.rotation.y),
                static_cast<float>(tf_msg.transform.rotation.z));
            const Eigen::Matrix3f rot = quat.normalized().toRotationMatrix();

            /* ----------------单遍完成变换、地面 ROI 过滤与 0/1 数组去背景---------------- */
            auto curr_dynamic = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            curr_dynamic->points.reserve(raw_cloud.size() / 4U);

            for (const auto& pt : raw_cloud.points)
            {
                if (std::isfinite(pt.x) == false ||
                    std::isfinite(pt.y) == false ||
                    std::isfinite(pt.z) == false)
                {
                    continue;
                }

                const Eigen::Vector3f p_map = rot * Eigen::Vector3f(pt.x, pt.y, pt.z) + trans;
                const float mx = p_map.x();
                const float my = p_map.y();
                const float mz = p_map.z();

                const bool in_roi =
                    (mx >= roi_x_min_ && mx <= roi_x_max_) &&
                    (my >= roi_y_min_ && my <= roi_y_max_) &&
                    (mz >= roi_z_min_ && mz <= roi_z_max_);
                if (in_roi == false)
                {
                    continue;
                }

                if (enable_rm2026_cutout_ && is_in_rm2026_cutout(mx, my))
                {
                    continue;
                }

                if (voxel_mask_.is_background(mx, my, mz) == false)
                {
                    pcl::PointXYZ out_pt;
                    out_pt.x = mx;
                    out_pt.y = my;
                    out_pt.z = mz;
                    curr_dynamic->points.push_back(out_pt);
                }
            }

            curr_dynamic->width = static_cast<uint32_t>(curr_dynamic->points.size());
            curr_dynamic->height = 1U;
            curr_dynamic->is_dense = true;

            /* ----------------维护固定长度滑动窗口并合并发布---------------- */
            frames_.push_back(curr_dynamic);
            while (static_cast<int>(frames_.size()) > accumulate_frames_)
            {
                frames_.pop_front();
            }

            size_t total_pts = 0U;
            for (const auto& frame : frames_)
            {
                total_pts += frame->points.size();
            }

            pcl::PointCloud<pcl::PointXYZ> merged_cloud;
            merged_cloud.points.reserve(total_pts);
            for (const auto& frame : frames_)
            {
                merged_cloud.points.insert(
                    merged_cloud.points.end(),
                    frame->points.begin(),
                    frame->points.end());
            }
            merged_cloud.width = static_cast<uint32_t>(merged_cloud.points.size());
            merged_cloud.height = 1U;
            merged_cloud.is_dense = true;

            sensor_msgs::msg::PointCloud2 out_msg;
            pcl::toROSMsg(merged_cloud, out_msg);
            out_msg.header.frame_id = map_frame_;
            out_msg.header.stamp = msg->header.stamp;
            pub_->publish(out_msg);
        }

        /* ----------------参数成员---------------- */
        std::string map_path_;
        std::string map_frame_;
        std::string lidar_frame_;
        float map_voxel_size_ = 0.1f;
        float mask_voxel_size_ = 0.05f;
        float clear_radius_ = 0.35f;
        int accumulate_frames_ = 3;
        float roi_x_min_ = 3.0f;
        float roi_x_max_ = 28.0f;
        float roi_y_min_ = 0.0f;
        float roi_y_max_ = 15.0f;
        float roi_z_min_ = 0.0f;
        float roi_z_max_ = 1.4f;
        bool enable_rm2026_cutout_ = false;

        /* ----------------状态与缓存成员---------------- */
        bool map_ready_ = false;
        VoxelMask voxel_mask_;
        std::deque<pcl::PointCloud<pcl::PointXYZ>::Ptr> frames_;

        /* ----------------ROS2 通信与 TF 句柄---------------- */
        tf2_ros::Buffer tf_buffer_;
        tf2_ros::TransformListener tf_listener_;
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
    };
}

RCLCPP_COMPONENTS_REGISTER_NODE(srm_radar::DynamicCloudNode)
