#pragma once

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include <memory>
#include <string>
#include <vector>

namespace rov_sim
{

class MulticamTf : public rclcpp::Node
{
public:
  explicit MulticamTf(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  geometry_msgs::msg::TransformStamped make_transform(
    const std::string & parent, const std::string & child,
    double x, double y, double z, double roll, double pitch, double yaw) const;

  std::string base_frame_;
  std::string frame_prefix_;
  std::vector<std::string> camera_names_;

  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};

}  // namespace rov_sim
