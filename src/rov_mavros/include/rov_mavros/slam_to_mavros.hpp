#pragma once

#include <Eigen/Geometry>

#include <geographic_msgs/msg/geo_point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <optional>
#include <string>

namespace rov_mavros
{

class SlamToMavros : public rclcpp::Node
{
public:
  explicit SlamToMavros(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void loadParameters();
  void poseCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
  void attitudeCallback(const sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void depthCallback(const std_msgs::msg::Float64::ConstSharedPtr msg);
  void originTimerCallback();

  bool lookupBaseToSensor();
  void anchor(const Eigen::Isometry3d & world_base, const Eigen::Vector3d & odom_position);
  void alignDepth(const Eigen::Isometry3d & world_base);
  void broadcastTf(
    const std_msgs::msg::Header & header, const Eigen::Isometry3d & odom_base);
  bool isJump(const Eigen::Isometry3d & world_base, double & distance, double & angle) const;

  std::string input_topic_;
  std::string sensor_frame_;
  std::string base_frame_;
  std::string odom_frame_;
  std::string attitude_topic_;
  std::string depth_topic_;
  std::string output_topic_;
  bool publish_tf_;
  double max_rate_;
  double position_variance_;
  double orientation_variance_;
  double velocity_variance_;
  double jump_distance_;
  double jump_angle_;
  double gap_time_;

  bool origin_enable_;
  std::string origin_topic_;
  double origin_latitude_;
  double origin_longitude_;
  double origin_altitude_;
  int origin_repeat_count_;
  double origin_period_;
  int origin_sent_{0};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr attitude_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr depth_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geographic_msgs::msg::GeoPointStamped>::SharedPtr origin_pub_;
  rclcpp::TimerBase::SharedPtr origin_timer_;

  std::optional<Eigen::Isometry3d> base_to_sensor_;
  std::optional<Eigen::Quaterniond> fc_attitude_;
  std::optional<double> fc_z_;
  std::optional<Eigen::Isometry3d> odom_from_world_;

  Eigen::Isometry3d last_world_base_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d last_odom_base_{Eigen::Isometry3d::Identity()};
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_publish_{0, 0, RCL_ROS_TIME};
  bool has_last_{false};
  int anchor_count_{0};
};

}  // namespace rov_mavros
