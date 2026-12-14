#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <string>

namespace rov_sim
{

class ImuConverter : public rclcpp::Node
{
public:
  explicit ImuConverter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void update_subscription();
  void imu_cb(const sensor_msgs::msg::Imu::ConstSharedPtr msg);

  std::string input_topic_;
  std::string output_topic_;
  double linear_accel_cov_;
  double angular_velocity_cov_;
  bool lazy_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr lazy_timer_;
};

}  // namespace rov_sim
