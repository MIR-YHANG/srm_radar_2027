#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <utility>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace srm_radar
{
    /* ----------------球坐标结构体---------------- */
    struct RayCell
    {
        pcl::PointXYZ farthest{};
        double max_dist = -1.0;
    };

    class LocalizationNode : public rclcpp::Node
    {
    public:
        explicit LocalizationNode(const rclcpp::NodeOptions& options)
            : Node("localization_node", options)
        {
            load_params();

            /* ----------------加载并一次性下采样静态场地点云---------------- */
            auto raw_map = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            if (pcl::io::loadPCDFile<pcl::PointXYZ>(map_path_, *raw_map) == -1 || raw_map->empty())
            {
                RCLCPP_ERROR(this->get_logger(), "Failed to load map PCD: %s", map_path_.c_str());
                return;
            }

            map_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            downsample(raw_map, map_cloud_);
            map_ready_ = true;

            RCLCPP_INFO(
                this->get_logger(),
                "Loaded map %s: %zu raw -> %zu downsampled points",
                map_path_.c_str(), raw_map->size(), map_cloud_->size());

            /* ----------------创建订阅、调试发布与 TF 广播器---------------- */
            sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                "/livox/lidar", 10,
                std::bind(&LocalizationNode::on_cloud, this, std::placeholders::_1));

            map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/livox/map", 10);
            filter_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/filter_map", 10);
            tf_pub_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

            /* ----------------每 5 秒发布一次静态地图供 RViz2 可视化---------------- */
            map_timer_ = this->create_wall_timer(
                std::chrono::seconds(5),
                std::bind(&LocalizationNode::on_map_timer, this));
        }

    private:
        /* ----------------读取 YAML 参数并构造 4x4 配准初值矩阵---------------- */
        void load_params()
        {
            map_path_ = this->declare_parameter<std::string>("map_pcd_path", "/home/yy/map_2027/RM2027.pcd");
            map_frame_ = this->declare_parameter<std::string>("map_frame", "rm_frame");
            lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", "livox_frame");

            const float init_x = static_cast<float>(this->declare_parameter<double>("init_x", -1.5));
            const float init_y = static_cast<float>(this->declare_parameter<double>("init_y", 9.0));
            const float init_z = static_cast<float>(this->declare_parameter<double>("init_z", 3.5));
            const float roll_deg = static_cast<float>(this->declare_parameter<double>("init_roll_deg", 0.0));
            const float pitch_deg = static_cast<float>(this->declare_parameter<double>("init_pitch_deg", 12.0));
            const float yaw_deg = static_cast<float>(this->declare_parameter<double>("init_yaw_deg", 0.0));

            /* ----------------max设计单纯是为了防呆，防止在参数设置过小时出现异常---------------- */
            accumulate_frames_ = std::max(1, static_cast<int>(this->declare_parameter<int>("accumulate_frames", 20)));
            grid_deg_ = std::max(0.02, this->declare_parameter<double>("grid_deg", 0.1));
            voxel_size_ = std::max(0.02f, static_cast<float>(this->declare_parameter<double>("voxel_size", 0.1)));
            fitness_max_ = this->declare_parameter<double>("fitness_max", 0.2);

            roi_x_min_ = static_cast<float>(this->declare_parameter<double>("roi_x_min", 5.0));
            roi_x_max_ = static_cast<float>(this->declare_parameter<double>("roi_x_max", 30.0));
            roi_y_min_ = static_cast<float>(this->declare_parameter<double>("roi_y_min", -10.0));
            roi_y_max_ = static_cast<float>(this->declare_parameter<double>("roi_y_max", 8.0));
            roi_z_max_ = static_cast<float>(this->declare_parameter<double>("roi_z_max", 7.0));

            /* ----------------欧拉角 (Z-Y-X) 与平移量拼装 4x4 齐次初值矩阵---------------- */
            constexpr float kDegToRad = static_cast<float>(M_PI / 180.0);
            Eigen::Matrix3f rot = (
                Eigen::AngleAxisf(yaw_deg * kDegToRad, Eigen::Vector3f::UnitZ()) *
                Eigen::AngleAxisf(pitch_deg * kDegToRad, Eigen::Vector3f::UnitY()) *
                Eigen::AngleAxisf(roll_deg * kDegToRad, Eigen::Vector3f::UnitX())
            ).toRotationMatrix();

            init_guess_.setIdentity();
            init_guess_.block<3, 3>(0, 0) = rot;
            init_guess_(0, 3) = init_x;
            init_guess_(1, 3) = init_y;
            init_guess_(2, 3) = init_z;
            tf_mat_ = init_guess_;
        }

        /* ----------------体素网格下采样封装---------------- */
        void downsample(
            const pcl::PointCloud<pcl::PointXYZ>::Ptr& in_cloud,
            const pcl::PointCloud<pcl::PointXYZ>::Ptr& out_cloud) const
        {
            pcl::VoxelGrid<pcl::PointXYZ> voxel;
            voxel.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
            voxel.setInputCloud(in_cloud);
            voxel.filter(*out_cloud);
        }

        /* ----------------点云回调：攒帧调度并持续广播 TF---------------- */
        void on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
        {
            if (aligned_ == false)
            {
                auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
                pcl::fromROSMsg(*msg, *cloud);

                frames_.push_back(cloud);
                while (static_cast<int>(frames_.size()) > accumulate_frames_)
                {
                    frames_.pop_front();
                }

                if (static_cast<int>(frames_.size()) == accumulate_frames_)
                {
                    auto src_cloud = build_source_cloud();
                    if (src_cloud->empty())
                    {
                        RCLCPP_WARN(this->get_logger(), "Filtered source cloud is empty, waiting for next frame");
                    }
                    else
                    {
                        run_gicp(src_cloud, msg->header.stamp);
                    }
                }
            }

            publish_tf(tf_mat_, msg->header.stamp);
        }

        /* ----------------球坐标最远点滤波与 ROI 裁切生成配准源点云---------------- */
        pcl::PointCloud<pcl::PointXYZ>::Ptr build_source_cloud()
        {
            grid_map_.clear();
            constexpr double kRadToDeg = 180.0 / M_PI;
            for (const auto& frame : frames_)
            {
                for (const auto& pt : frame->points)
                {
                    const double xy = std::hypot(pt.x, pt.y);
                    const double az_deg = std::atan2(pt.y, pt.x) * kRadToDeg;
                    const double el_deg = std::atan2(pt.z, xy) * kRadToDeg;
                    const int az_idx = static_cast<int>(std::floor(az_deg / grid_deg_));
                    const int el_idx = static_cast<int>(std::floor(el_deg / grid_deg_));
                    const double dist = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);

                    RayCell& cell = grid_map_[{az_idx, el_idx}];
                    if (dist > cell.max_dist)
                    {
                        cell.farthest = pt;
                        cell.max_dist = dist;
                    }
                }
            }

            /* ----------------按雷达系有效范围裁切后下采样---------------- */
            auto roi_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            for (const auto& item : grid_map_)
            {
                const auto& pt = item.second.farthest;
                const bool in_roi =
                    (item.second.max_dist > 0.0) &&
                    (pt.x > roi_x_min_ && pt.x < roi_x_max_) &&
                    (pt.y > roi_y_min_ && pt.y < roi_y_max_) &&
                    (pt.z < roi_z_max_);
                if (in_roi)
                {
                    roi_cloud->push_back(pt);
                }
            }

            auto src_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            downsample(roi_cloud, src_cloud);
            return src_cloud;
        }

        /* ----------------发布过滤点云并执行带初值的 GICP 配准---------------- */
        void run_gicp(
            const pcl::PointCloud<pcl::PointXYZ>::Ptr& src_cloud,
            const rclcpp::Time& stamp)
        {
            sensor_msgs::msg::PointCloud2 filter_msg;
            pcl::toROSMsg(*src_cloud, filter_msg);
            filter_msg.header.frame_id = lidar_frame_;
            filter_msg.header.stamp = stamp;
            filter_pub_->publish(filter_msg);

            pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
            gicp.setInputTarget(map_cloud_);
            gicp.setInputSource(src_cloud);

            pcl::PointCloud<pcl::PointXYZ> aligned_out;
            gicp.align(aligned_out, init_guess_);

            const double score = gicp.getFitnessScore();
            tf_mat_ = gicp.getFinalTransformation();

            RCLCPP_INFO(
                this->get_logger(),
                "GICP finished: converged=%d score=%.4f t=(%.2f, %.2f, %.2f)",
                gicp.hasConverged() ? 1 : 0, score,
                tf_mat_(0, 3), tf_mat_(1, 3), tf_mat_(2, 3));

            if (gicp.hasConverged() && score < fitness_max_)
            {
                aligned_ = true;
                frames_.clear();
                grid_map_.clear();
                RCLCPP_INFO(this->get_logger(), "Localization locked (score %.4f < %.4f)", score, fitness_max_);
            }
        }

        /* ----------------将 4x4 矩阵拆分为平移 + 四元数广播 TF---------------- */
        void publish_tf(const Eigen::Matrix4f& mat, const rclcpp::Time& stamp)
        {
            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header.stamp = stamp;
            tf_msg.header.frame_id = map_frame_;
            tf_msg.child_frame_id = lidar_frame_;

            tf_msg.transform.translation.x = mat(0, 3);
            tf_msg.transform.translation.y = mat(1, 3);
            tf_msg.transform.translation.z = mat(2, 3);

            Eigen::Quaternionf q(mat.block<3, 3>(0, 0));
            q.normalize();
            tf_msg.transform.rotation.x = q.x();
            tf_msg.transform.rotation.y = q.y();
            tf_msg.transform.rotation.z = q.z();
            tf_msg.transform.rotation.w = q.w();

            tf_pub_->sendTransform(tf_msg);
        }

        /* ----------------定时发布场地点云供 RViz2 显示---------------- */
        void on_map_timer()
        {
            if (map_ready_)
            {
                sensor_msgs::msg::PointCloud2 map_msg;
                pcl::toROSMsg(*map_cloud_, map_msg);
                map_msg.header.frame_id = map_frame_;
                map_msg.header.stamp = this->now();
                map_pub_->publish(map_msg);
            }
        }

        /* ----------------参数成员---------------- */
        std::string map_path_;
        std::string map_frame_;
        std::string lidar_frame_;
        int accumulate_frames_ = 20;
        double grid_deg_ = 0.1;
        float voxel_size_ = 0.1f;
        double fitness_max_ = 0.2;
        float roi_x_min_ = 5.0f;
        float roi_x_max_ = 30.0f;
        float roi_y_min_ = -10.0f;
        float roi_y_max_ = 8.0f;
        float roi_z_max_ = 7.0f;

        /* ----------------配准状态与缓存成员---------------- */
        bool map_ready_ = false;
        bool aligned_ = false;
        Eigen::Matrix4f init_guess_ = Eigen::Matrix4f::Identity();
        Eigen::Matrix4f tf_mat_ = Eigen::Matrix4f::Identity();
        pcl::PointCloud<pcl::PointXYZ>::Ptr map_cloud_;
        std::deque<pcl::PointCloud<pcl::PointXYZ>::Ptr> frames_;
        std::map<std::pair<int, int>, RayCell> grid_map_;

        /* ----------------ROS2 通信句柄---------------- */
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filter_pub_;
        rclcpp::TimerBase::SharedPtr map_timer_;
        std::shared_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
    };
}

RCLCPP_COMPONENTS_REGISTER_NODE(srm_radar::LocalizationNode)
