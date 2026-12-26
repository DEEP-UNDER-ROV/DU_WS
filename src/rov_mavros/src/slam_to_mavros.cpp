#include "rov_mavros/slam_to_mavros.hpp"

#include <tf2/exceptions.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <vector>

namespace rov_mavros
{

namespace
{

Eigen::Isometry3d toIsometry(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() << pose.position.x, pose.position.y, pose.position.z;
  t.linear() = Eigen::Quaterniond(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
    .normalized().toRotationMatrix();
  return t;
}

Eigen::Isometry3d toIsometry(const geometry_msgs::msg::Transform & transform)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() << transform.translation.x, transform.translation.y, transform.translation.z;
  t.linear() = Eigen::Quaterniond(
    transform.rotation.w, transform.rotation.x, transform.rotation.y, transform.rotation.z)
    .normalized().toRotationMatrix();
  return t;
}

geometry_msgs::msg::TransformStamped toTransform(
  const Eigen::Isometry3d & t, const std::string & parent, const std::string & child,
  const builtin_interfaces::msg::Time & stamp)
{
  geometry_msgs::msg::TransformStamped out;
  out.header.stamp = stamp;
  out.header.frame_id = parent;
  out.child_frame_id = child;
  const Eigen::Quaterniond q(t.linear());
  out.transform.translation.x = t.translation().x();
  out.transform.translation.y = t.translation().y();
  out.transform.translation.z = t.translation().z();
  out.transform.rotation.w = q.w();
  out.transform.rotation.x = q.x();
  out.transform.rotation.y = q.y();
  out.transform.rotation.z = q.z();
  return out;
}

Eigen::Vector3d rollPitchYaw(const Eigen::Matrix3d & r)
{
  const double roll = std::atan2(r(2, 1), r(2, 2));
  const double pitch = std::asin(std::clamp(-r(2, 0), -1.0, 1.0));
  const double yaw = std::atan2(r(1, 0), r(0, 0));
  return Eigen::Vector3d(roll, pitch, yaw);
}

bool isFinite(const geometry_msgs::msg::Pose & pose)
{
  return std::isfinite(pose.position.x) && std::isfinite(pose.position.y) &&
         std::isfinite(pose.position.z) && std::isfinite(pose.orientation.x) &&
         std::isfinite(pose.orientation.y) && std::isfinite(pose.orientation.z) &&
         std::isfinite(pose.orientation.w);
}

}  // namespace

SlamToMavros::SlamToMavros(const rclcpp::NodeOptions & options)
: Node("slam_to_mavros", options)
{
  loadParameters();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  if (publish_tf_) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(output_topic_, 10);
  pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    input_topic_, rclcpp::SensorDataQoS(),
    std::bind(&SlamToMavros::poseCallback, this, std::placeholders::_1));
  attitude_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    attitude_topic_, rclcpp::SensorDataQoS(),
    std::bind(&SlamToMavros::attitudeCallback, this, std::placeholders::_1));
  depth_sub_ = create_subscription<std_msgs::msg::Float64>(
    depth_topic_, rclcpp::SensorDataQoS(),
    std::bind(&SlamToMavros::depthCallback, this, std::placeholders::_1));

  if (origin_enable_) {
    origin_pub_ = create_publisher<geographic_msgs::msg::GeoPointStamped>(origin_topic_, 10);
  }

  RCLCPP_INFO(
    get_logger(), "%s (pose of %s) -> %s as %s in %s, attitude from %s",
    input_topic_.c_str(), sensor_frame_.c_str(), output_topic_.c_str(), base_frame_.c_str(),
    odom_frame_.c_str(), attitude_topic_.c_str());
}

void SlamToMavros::loadParameters()
{
  input_topic_ = declare_parameter<std::string>("input.topic", "/rov_perception/orb_slam3/pose");
  sensor_frame_ = declare_parameter<std::string>("input.frame", "camera_link");
  base_frame_ = declare_parameter<std::string>("frame.base", "base_link");
  odom_frame_ = declare_parameter<std::string>("frame.odom", "odom");
  publish_tf_ = declare_parameter<bool>("frame.publish_tf", true);
  attitude_topic_ = declare_parameter<std::string>("attitude.topic", "/mavros/imu/data");
  depth_topic_ = declare_parameter<std::string>("depth.topic", "/mavros/global_position/rel_alt");

  output_topic_ = declare_parameter<std::string>("output.topic", "/mavros/odometry/out");
  max_rate_ = declare_parameter<double>("output.max_rate", 30.0);
  position_variance_ = declare_parameter<double>("output.covariance.position", 0.01);
  orientation_variance_ = declare_parameter<double>("output.covariance.orientation", 0.0025);
  velocity_variance_ = declare_parameter<double>("output.covariance.velocity", 0.01);

  jump_distance_ = declare_parameter<double>("jump.distance", 0.5);
  jump_angle_ = declare_parameter<double>("jump.angle", 0.35);
  gap_time_ = declare_parameter<double>("gap.time", 1.0);

  origin_enable_ = declare_parameter<bool>("origin.enable", true);
  origin_topic_ = declare_parameter<std::string>(
    "origin.topic", "/mavros/global_position/set_gp_origin");
  origin_latitude_ = declare_parameter<double>("origin.latitude", 33.810313);
  origin_longitude_ = declare_parameter<double>("origin.longitude", -118.393867);
  origin_altitude_ = declare_parameter<double>("origin.altitude", 0.0);
  origin_repeat_count_ = declare_parameter<int>("origin.repeat_count", 10);
  origin_period_ = declare_parameter<double>("origin.period", 1.0);
}

void SlamToMavros::attitudeCallback(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
  const auto & o = msg->orientation;
  if (o.w == 0.0 && o.x == 0.0 && o.y == 0.0 && o.z == 0.0) {
    return;
  }
  fc_attitude_ = Eigen::Quaterniond(o.w, o.x, o.y, o.z).normalized();
}

void SlamToMavros::depthCallback(const std_msgs::msg::Float64::ConstSharedPtr msg)
{
  if (std::isfinite(msg->data)) {
    fc_z_ = msg->data;
  }
}

bool SlamToMavros::lookupBaseToSensor()
{
  if (base_to_sensor_) {
    return true;
  }
  try {
    const auto tf = tf_buffer_->lookupTransform(base_frame_, sensor_frame_, tf2::TimePointZero);
    base_to_sensor_ = toIsometry(tf.transform);
    RCLCPP_INFO(get_logger(), "found %s -> %s", base_frame_.c_str(), sensor_frame_.c_str());
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for tf: %s", ex.what());
    return false;
  }
}

// odom_base is set to the given position with the flight controller's attitude and depth,
// so the first pose and every pose after a SLAM jump continue where the FC already is
void SlamToMavros::anchor(const Eigen::Isometry3d & world_base, const Eigen::Vector3d & odom_position)
{
  Eigen::Isometry3d odom_base = Eigen::Isometry3d::Identity();
  odom_base.translation() << odom_position.x(), odom_position.y(), *fc_z_;
  odom_base.linear() = fc_attitude_->toRotationMatrix();
  odom_from_world_ = odom_base * world_base.inverse();
  ++anchor_count_;

  // the FC is connected once its attitude arrives, so the origin is sent from the first anchor on
  if (origin_enable_ && !origin_timer_) {
    origin_timer_ = create_wall_timer(
      std::chrono::duration<double>(origin_period_),
      std::bind(&SlamToMavros::originTimerCallback, this));
  }

  const Eigen::Vector3d rpy = rollPitchYaw(odom_base.linear()) * 180.0 / M_PI;
  RCLCPP_INFO(
    get_logger(), "anchored %s (#%d) at (%.2f, %.2f, %.2f) rpy (%.1f, %.1f, %.1f) deg",
    odom_frame_.c_str(), anchor_count_, odom_position.x(), odom_position.y(), *fc_z_,
    rpy.x(), rpy.y(), rpy.z());
}

// the FC resets its height to odom z when it starts using SLAM again after a gap
void SlamToMavros::alignDepth(const Eigen::Isometry3d & world_base)
{
  odom_from_world_->translation().z() += *fc_z_ - (*odom_from_world_ * world_base).translation().z();
}

bool SlamToMavros::isJump(const Eigen::Isometry3d & world_base, double & distance, double & angle) const
{
  distance = (world_base.translation() - last_world_base_.translation()).norm();
  angle = Eigen::AngleAxisd(last_world_base_.linear().transpose() * world_base.linear()).angle();
  return distance > jump_distance_ || angle > jump_angle_;
}

// map -> odom takes the re-anchoring steps, odom -> base_link only steps in depth to match the FC
void SlamToMavros::broadcastTf(
  const std_msgs::msg::Header & header, const Eigen::Isometry3d & odom_base)
{
  tf_broadcaster_->sendTransform(
    std::vector<geometry_msgs::msg::TransformStamped>{
      toTransform(odom_from_world_->inverse(), header.frame_id, odom_frame_, header.stamp),
      toTransform(odom_base, odom_frame_, base_frame_, header.stamp)});
}

void SlamToMavros::poseCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
{
  if (!isFinite(msg->pose)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "NaN in SLAM pose, tracking lost");
    return;
  }
  if (!lookupBaseToSensor()) {
    return;
  }
  if (!fc_attitude_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "waiting for attitude on %s", attitude_topic_.c_str());
    return;
  }

  if (!fc_z_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "waiting for depth on %s", depth_topic_.c_str());
    return;
  }

  const rclcpp::Time stamp(msg->header.stamp, RCL_ROS_TIME);
  const Eigen::Isometry3d world_sensor = toIsometry(msg->pose);
  const Eigen::Isometry3d world_base = world_sensor * base_to_sensor_->inverse();

  if (!odom_from_world_) {
    anchor(world_base, Eigen::Vector3d::Zero());
  } else {
    double distance = 0.0;
    double angle = 0.0;
    if (isJump(world_base, distance, angle)) {
      RCLCPP_WARN(
        get_logger(), "SLAM jumped %.2f m, %.1f deg: re-anchoring", distance, angle * 180.0 / M_PI);
      anchor(world_base, last_odom_base_.translation());
      has_last_ = false;
    } else if ((stamp - last_stamp_).seconds() > gap_time_) {
      alignDepth(world_base);
      has_last_ = false;
    }
  }

  const Eigen::Isometry3d odom_base = *odom_from_world_ * world_base;

  Eigen::Vector3d velocity_body = Eigen::Vector3d::Zero();
  if (has_last_) {
    const double dt = (stamp - last_stamp_).seconds();
    if (dt <= 0.0) {
      return;
    }
    const Eigen::Vector3d velocity_odom =
      (odom_base.translation() - last_odom_base_.translation()) / dt;
    velocity_body = odom_base.linear().transpose() * velocity_odom;
  }
  last_world_base_ = world_base;
  last_odom_base_ = odom_base;
  last_stamp_ = stamp;
  has_last_ = true;

  if (publish_tf_) {
    broadcastTf(msg->header, odom_base);
  }

  if (max_rate_ > 0.0 && last_publish_.nanoseconds() != 0 &&
    (stamp - last_publish_).seconds() < 1.0 / max_rate_)
  {
    return;
  }
  last_publish_ = stamp;

  nav_msgs::msg::Odometry out;
  out.header.stamp = msg->header.stamp;
  out.header.frame_id = odom_frame_;
  out.child_frame_id = base_frame_;

  const Eigen::Quaterniond q(odom_base.linear());
  out.pose.pose.position.x = odom_base.translation().x();
  out.pose.pose.position.y = odom_base.translation().y();
  out.pose.pose.position.z = odom_base.translation().z();
  out.pose.pose.orientation.w = q.w();
  out.pose.pose.orientation.x = q.x();
  out.pose.pose.orientation.y = q.y();
  out.pose.pose.orientation.z = q.z();

  out.twist.twist.linear.x = velocity_body.x();
  out.twist.twist.linear.y = velocity_body.y();
  out.twist.twist.linear.z = velocity_body.z();

  for (int i = 0; i < 3; ++i) {
    out.pose.covariance[i * 7] = position_variance_;
    out.pose.covariance[21 + i * 7] = orientation_variance_;
    out.twist.covariance[i * 7] = velocity_variance_;
    out.twist.covariance[21 + i * 7] = velocity_variance_;
  }
  odom_pub_->publish(out);

  const Eigen::Vector3d rpy = rollPitchYaw(odom_base.linear()) * 180.0 / M_PI;
  const Eigen::Vector3d fc_rpy = rollPitchYaw(fc_attitude_->toRotationMatrix()) * 180.0 / M_PI;
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000,
    "pos (%.2f, %.2f, %.2f) rpy (%.1f, %.1f, %.1f) fc rpy (%.1f, %.1f, %.1f)",
    odom_base.translation().x(), odom_base.translation().y(), odom_base.translation().z(),
    rpy.x(), rpy.y(), rpy.z(), fc_rpy.x(), fc_rpy.y(), fc_rpy.z());
}

void SlamToMavros::originTimerCallback()
{
  geographic_msgs::msg::GeoPointStamped origin;
  origin.header.stamp = now();
  origin.position.latitude = origin_latitude_;
  origin.position.longitude = origin_longitude_;
  origin.position.altitude = origin_altitude_;
  origin_pub_->publish(origin);

  if (++origin_sent_ >= origin_repeat_count_) {
    origin_timer_->cancel();
    RCLCPP_INFO(
      get_logger(), "EKF origin sent %d times on %s", origin_sent_, origin_pub_->get_topic_name());
  }
}

}  // namespace rov_mavros
