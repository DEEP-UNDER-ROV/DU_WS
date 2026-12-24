#include "rov_sim/imu_converter.hpp"

namespace rov_sim
{

ImuConverter::ImuConverter(const rclcpp::NodeOptions & options)
: Node("imu_converter", options)
{
  input_topic_ = declare_parameter<std::string>("input.topic", "rov_perception/camera/imu_raw");
  output_topic_ = declare_parameter<std::string>("output.topic", "rov_perception/camera/imu");
  linear_accel_cov_ = declare_parameter<double>("covariance.linear_accel", 0.01);
  angular_velocity_cov_ = declare_parameter<double>("covariance.angular_velocity", 0.01);
  lazy_ = declare_parameter<bool>("lazy", true);

  pub_ = create_publisher<sensor_msgs::msg::Imu>(output_topic_, rclcpp::SensorDataQoS().keep_last(100));

  if (lazy_) {
    lazy_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {update_subscription();});
  } else {
    update_subscription();
  }
}

void ImuConverter::update_subscription()
{
  const bool wanted = !lazy_ || pub_->get_subscription_count() > 0;
  if (wanted && !sub_) {
    sub_ = create_subscription<sensor_msgs::msg::Imu>(
      input_topic_, rclcpp::SensorDataQoS().keep_last(100),
      std::bind(&ImuConverter::imu_cb, this, std::placeholders::_1));
  } else if (!wanted && sub_) {
    sub_.reset();
  }
}

void ImuConverter::imu_cb(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
  auto out = std::make_unique<sensor_msgs::msg::Imu>();
  out->header = msg->header;
  out->angular_velocity = msg->angular_velocity;
  out->linear_acceleration = msg->linear_acceleration;

  out->orientation.x = 0.0;
  out->orientation.y = 0.0;
  out->orientation.z = 0.0;
  out->orientation.w = 0.0;
  out->orientation_covariance.fill(0.0);
  out->orientation_covariance[0] = -1.0;

  out->angular_velocity_covariance.fill(0.0);
  out->linear_acceleration_covariance.fill(0.0);
  for (size_t i = 0; i < 3; ++i) {
    out->angular_velocity_covariance[i * 4] = angular_velocity_cov_;
    out->linear_acceleration_covariance[i * 4] = linear_accel_cov_;
  }

  pub_->publish(std::move(out));
}

}  // namespace rov_sim
