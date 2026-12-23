#include "rov_sim/multicam_tf.hpp"

#include <tf2/LinearMath/Quaternion.h>

#include <cmath>
#include <stdexcept>

namespace rov_sim
{

MulticamTf::MulticamTf(const rclcpp::NodeOptions & options)
: Node("multicam_tf", options)
{
  base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
  camera_names_ = declare_parameter<std::vector<std::string>>(
    "cameras.names", std::vector<std::string>{});

  // same prefix as the gz frame ids: namespace rov_1 gives rov_1/
  const std::string ns = get_namespace();
  frame_prefix_ = ns == "/" ? "" : ns.substr(1) + "/";

  broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  for (const auto & name : camera_names_) {
    const auto pose = declare_parameter<std::vector<double>>(
      "cameras." + name + ".pose", std::vector<double>{});
    if (pose.size() != 6) {
      throw std::invalid_argument("cameras." + name + ".pose needs x, y, z, roll, pitch, yaw");
    }

    const std::string link = frame_prefix_ + "cam_" + name + "_link";
    const std::string optical = frame_prefix_ + "cam_" + name + "_optical_frame";

    transforms.push_back(make_transform(
      frame_prefix_ + base_frame_, link, pose[0], pose[1], pose[2], pose[3], pose[4], pose[5]));
    transforms.push_back(make_transform(link, optical, 0.0, 0.0, 0.0, -M_PI_2, 0.0, -M_PI_2));
  }

  broadcaster_->sendTransform(transforms);
  RCLCPP_INFO(get_logger(), "Published static TF for %zu cameras", camera_names_.size());
}

geometry_msgs::msg::TransformStamped MulticamTf::make_transform(
  const std::string & parent, const std::string & child,
  double x, double y, double z, double roll, double pitch, double yaw) const
{
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);

  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = now();
  t.header.frame_id = parent;
  t.child_frame_id = child;
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.translation.z = z;
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();
  return t;
}

}  // namespace rov_sim
