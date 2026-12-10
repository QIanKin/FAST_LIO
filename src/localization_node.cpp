#include "mapping_backend.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace
{
using Pose = Eigen::Isometry3d;
using CloudMessage = sensor_msgs::msg::PointCloud2;
using Odometry = nav_msgs::msg::Odometry;
using InitialPose = geometry_msgs::msg::PoseWithCovarianceStamped;

constexpr double tracking_retry_radius = 12.0;
constexpr int wide_search_max_iterations = 40;

std::optional<Pose> to_pose(const geometry_msgs::msg::Pose &message)
{
    const auto &p = message.position;
    const auto &q = message.orientation;
    const Eigen::Vector3d position(p.x, p.y, p.z);
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!position.allFinite() || !rotation.coeffs().allFinite() || rotation.norm() < 1e-6)
        return std::nullopt;

    Pose pose = Pose::Identity();
    pose.translation() = position;
    pose.linear() = rotation.normalized().toRotationMatrix();
    return pose;
}

class LocalizationNode : public rclcpp::Node
{
public:
    LocalizationNode()
    : Node("fast_lio_localization"),
      map_frame_(declare_parameter<std::string>("localization.map_frame", "map")),
      initial_radius_(declare_parameter<double>("localization.initial_map_radius", 25.0)),
      tracking_radius_(declare_parameter<double>("localization.tracking_map_radius", 5.0)),
      tracking_max_iterations_(declare_parameter<int>("localization.tracking_max_iterations", 15)),
      min_overlap_(declare_parameter<double>("localization.initial_min_overlap", 0.35)),
      smooth_alpha_(declare_parameter<double>("localization.smooth_alpha", 0.5)),
      tf_buffer_(get_clock()), tf_listener_(tf_buffer_), tf_broadcaster_(*this)
    {
        const double update_hz = declare_parameter<double>("localization.update_hz", 1.0);
        if (map_frame_.empty() || map_frame_ == "odom" || map_frame_ == "body" ||
            !std::isfinite(initial_radius_) || initial_radius_ <= 3.0 ||
            !std::isfinite(tracking_radius_) || tracking_radius_ <= 1.0 ||
            tracking_max_iterations_ <= 0 ||
            !std::isfinite(min_overlap_) || min_overlap_ <= 0.0 || min_overlap_ > 1.0 ||
            !std::isfinite(smooth_alpha_) || smooth_alpha_ <= 0.0 || smooth_alpha_ > 1.0 ||
            !std::isfinite(update_hz) || update_hz <= 0.0)
            throw std::invalid_argument("Invalid localization parameters");

        const auto default_path = (std::filesystem::path(ROOT_DIR) / ".." / "map" / "map.pcd").lexically_normal();
        const auto path = declare_parameter<std::string>("map_file_path", default_path.string());
        const auto voxel_size = declare_parameter<double>("localization.map_voxel_size", 0.20);
        map_ = fast_lio_map::load_prior_map(path, voxel_size);

        // VIEWPOINT stores the lidar pose, while the live cloud is expressed in IMU body.
        const auto translation = declare_parameter<std::vector<double>>("mapping.extrinsic_T", {0.0, 0.0, 0.0});
        const auto rotation = declare_parameter<std::vector<double>>("mapping.extrinsic_R",
            {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
        if (translation.size() != 3 || rotation.size() != 9)
            throw std::invalid_argument("Invalid localization LiDAR extrinsics");
        Pose body_from_lidar = Pose::Identity();
        body_from_lidar.translation() = Eigen::Map<const Eigen::Vector3d>(translation.data());
        body_from_lidar.linear() = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(rotation.data());
        const auto lidar_rotation = body_from_lidar.linear();
        if (!body_from_lidar.matrix().allFinite() ||
            !(lidar_rotation.transpose() * lidar_rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
            lidar_rotation.determinant() <= 0.0)
            throw std::invalid_argument("Invalid localization LiDAR rotation or translation");
        startup_guess_ = map_.start_pose * body_from_lidar.inverse();

        status_pub_ = create_publisher<std_msgs::msg::String>("/localization/status", rclcpp::QoS(1).transient_local());
        pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/localization/pose", 10);
        map_pub_ = create_publisher<CloudMessage>("/Laser_map", rclcpp::QoS(1).transient_local());
        set_status("waiting_for_initial_alignment");

        pcl::toROSMsg(*map_.cloud, map_message_);
        map_message_.header.frame_id = map_frame_;
        map_message_.header.stamp = now();
        map_pub_->publish(map_message_);

        cloud_sub_.subscribe(this, "/cloud_registered_body", rmw_qos_profile_sensor_data);
        odom_sub_.subscribe(this, "/Odometry", rmw_qos_profile_default);
        sync_ = std::make_unique<message_filters::TimeSynchronizer<CloudMessage, Odometry>>(cloud_sub_, odom_sub_, 10);
        sync_->registerCallback(std::bind(&LocalizationNode::receive_scan, this,
            std::placeholders::_1, std::placeholders::_2));
        odom_sub_.registerCallback(std::bind(&LocalizationNode::publish_odometry_in_map, this, std::placeholders::_1));
        initial_pose_sub_ = create_subscription<InitialPose>("/initialpose", 10,
            std::bind(&LocalizationNode::receive_initial_pose, this, std::placeholders::_1));

        registration_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        map_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0), [this]() {
            if (map_pub_->get_subscription_count() > 0)
            {
                map_message_.header.stamp = now();
                map_pub_->publish(map_message_);
            }
        }, registration_group_);
        registration_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / update_hz),
            std::bind(&LocalizationNode::register_latest_scan, this), registration_group_);
        RCLCPP_INFO(get_logger(), "Loaded localization map %s (%zu points)", path.c_str(), map_.cloud->size());
    }

private:
    struct Scan
    {
        CloudMessage::ConstSharedPtr cloud;
        Pose odom_from_body;
    };

    void set_status(const std::string &status)
    {
        if (status == status_)
            return;
        status_ = status;
        std_msgs::msg::String message;
        message.data = status;
        status_pub_->publish(message);
        RCLCPP_INFO(get_logger(), "Localization: %s", status.c_str());
    }

    void receive_scan(const CloudMessage::ConstSharedPtr &cloud, const Odometry::ConstSharedPtr &odom)
    {
        if (cloud->header.frame_id != "body" || odom->header.frame_id != "odom" || odom->child_frame_id != "body")
            return;
        const auto pose = to_pose(odom->pose.pose);
        if (!pose)
            return;
        std::lock_guard<std::mutex> lock(mutex_);
        latest_scan_ = Scan{cloud, *pose};
    }

    void receive_initial_pose(const InitialPose::ConstSharedPtr &message)
    {
        const auto map_from_base = to_pose(message->pose.pose);
        if (message->header.frame_id != map_frame_ || !map_from_base)
        {
            RCLCPP_WARN(get_logger(), "Initial pose must be a valid base_link pose in %s", map_frame_.c_str());
            return;
        }

        try
        {
            const auto transform = tf_buffer_.lookupTransform("base_link", "body", tf2::TimePointZero);
            const auto &t = transform.transform.translation;
            Pose base_from_body = Pose::Identity();
            base_from_body.translation() = Eigen::Vector3d(t.x, t.y, t.z);
            const auto &q = transform.transform.rotation;
            base_from_body.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();

            std::lock_guard<std::mutex> lock(mutex_);
            manual_guess_ = *map_from_base * base_from_body;
            latest_scan_.reset();
            initial_guess_from_odom_.reset();
            ++initial_pose_revision_;
            set_status("waiting_for_initial_alignment");
        }
        catch (const tf2::TransformException &error)
        {
            RCLCPP_WARN(get_logger(), "Cannot use initial pose without base_link <- body TF: %s", error.what());
        }
    }

    void register_latest_scan()
    {
        std::optional<Scan> scan;
        Pose guess = Pose::Identity();
        bool initial_alignment;
        std::uint64_t revision;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!latest_scan_)
            {
                if (status_ == "tracking")
                    set_status("tracking_lost");
                return;
            }
            scan = std::exchange(latest_scan_, std::nullopt);
            revision = initial_pose_revision_;
            initial_alignment = manual_guess_.has_value() || !map_from_odom_;
            if (initial_alignment)
            {
                if (!initial_guess_from_odom_)
                    initial_guess_from_odom_ = manual_guess_.value_or(startup_guess_) * scan->odom_from_body.inverse();
                guess = *initial_guess_from_odom_ * scan->odom_from_body;
            }
            else
                guess = *map_from_odom_ * scan->odom_from_body;
        }

        const auto radius = initial_alignment ? initial_radius_ : tracking_radius_;
        const auto max_iterations = initial_alignment ? wide_search_max_iterations : tracking_max_iterations_;
        std::optional<Pose> match;
        try
        {
            auto cloud = pcl::make_shared<fast_lio_map::Cloud>();
            pcl::fromROSMsg(*scan->cloud, *cloud);
            match = fast_lio_map::align_scan_to_prior(
                map_, cloud, guess, radius, min_overlap_, initial_alignment, max_iterations);
            if (!match && !initial_alignment && tracking_radius_ < tracking_retry_radius)
            {
                match = fast_lio_map::align_scan_to_prior(
                    map_, cloud, guess, tracking_retry_radius, min_overlap_, false, wide_search_max_iterations);
            }
        }
        catch (const std::exception &error)
        {
            RCLCPP_WARN(get_logger(), "Map registration failed: %s", error.what());
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (revision != initial_pose_revision_)
            return;
        if (!match)
        {
            set_status(initial_alignment ? "initial_alignment_failed" : "tracking_lost");
            return;
        }

        Pose correction = *match * scan->odom_from_body.inverse();
        if (!initial_alignment)
        {
            correction.translation() = (1.0 - smooth_alpha_) * map_from_odom_->translation() +
                smooth_alpha_ * correction.translation();
            const Eigen::Quaterniond old_rotation(map_from_odom_->rotation());
            const Eigen::Quaterniond new_rotation(correction.rotation());
            correction.linear() = old_rotation.slerp(smooth_alpha_, new_rotation).normalized().toRotationMatrix();
        }
        map_from_odom_ = correction;
        manual_guess_.reset();
        initial_guess_from_odom_.reset();
        set_status("tracking");
    }

    void publish_odometry_in_map(const Odometry::ConstSharedPtr &odom)
    {
        if (odom->header.frame_id != "odom" || odom->child_frame_id != "body")
            return;
        const auto odom_from_body = to_pose(odom->pose.pose);
        if (!odom_from_body)
            return;

        std::lock_guard<std::mutex> lock(mutex_);
        if (!map_from_odom_)
            return;

        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = odom->header.stamp;
        transform.header.frame_id = map_frame_;
        transform.child_frame_id = "odom";
        const auto &t = map_from_odom_->translation();
        const Eigen::Quaterniond q(map_from_odom_->rotation());
        transform.transform.translation.x = t.x();
        transform.transform.translation.y = t.y();
        transform.transform.translation.z = t.z();
        transform.transform.rotation.x = q.x();
        transform.transform.rotation.y = q.y();
        transform.transform.rotation.z = q.z();
        transform.transform.rotation.w = q.w();
        tf_broadcaster_.sendTransform(transform);

        if (status_ != "tracking")
            return;
        const Pose map_from_body = *map_from_odom_ * *odom_from_body;
        const auto &p = map_from_body.translation();
        const Eigen::Quaterniond rotation(map_from_body.rotation());
        geometry_msgs::msg::PoseStamped pose;
        pose.header = transform.header;
        pose.pose.position.x = p.x();
        pose.pose.position.y = p.y();
        pose.pose.position.z = p.z();
        pose.pose.orientation.x = rotation.x();
        pose.pose.orientation.y = rotation.y();
        pose.pose.orientation.z = rotation.z();
        pose.pose.orientation.w = rotation.w();
        pose_pub_->publish(pose);
    }

    const std::string map_frame_;
    const double initial_radius_, tracking_radius_;
    const int tracking_max_iterations_;
    const double min_overlap_, smooth_alpha_;
    fast_lio_map::PriorMap map_;
    Pose startup_guess_ = Pose::Identity();
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    tf2_ros::TransformBroadcaster tf_broadcaster_;
    message_filters::Subscriber<CloudMessage> cloud_sub_;
    message_filters::Subscriber<Odometry> odom_sub_;
    std::unique_ptr<message_filters::TimeSynchronizer<CloudMessage, Odometry>> sync_;
    rclcpp::Subscription<InitialPose>::SharedPtr initial_pose_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<CloudMessage>::SharedPtr map_pub_;
    CloudMessage map_message_;
    rclcpp::CallbackGroup::SharedPtr registration_group_;
    rclcpp::TimerBase::SharedPtr registration_timer_;
    rclcpp::TimerBase::SharedPtr map_timer_;

    std::mutex mutex_;
    std::optional<Scan> latest_scan_;
    std::optional<Pose> manual_guess_;
    std::optional<Pose> initial_guess_from_odom_;
    std::optional<Pose> map_from_odom_;
    std::uint64_t initial_pose_revision_ = 0;
    std::string status_;
};
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try
    {
        auto node = std::make_shared<LocalizationNode>();
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
        executor.add_node(node);
        executor.spin();
    }
    catch (const std::exception &error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("fast_lio_localization"), "%s", error.what());
        rclcpp::shutdown();
        return EXIT_FAILURE;
    }
    if (rclcpp::ok())
        rclcpp::shutdown();
    return EXIT_SUCCESS;
}
