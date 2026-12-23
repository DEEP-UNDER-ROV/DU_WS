#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <deque>
#include <random>
#include <string>
#include <vector>

namespace rov_sim
{

class DepthConverter : public rclcpp::Node
{
public:
  explicit DepthConverter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void update_subscription();
  void depth_cb(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  void texture_cb(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  bool compute_texture_mask(const sensor_msgs::msg::Image & depth);

  std::string input_topic_;
  std::string output_topic_;
  double scale_;
  double min_range_;
  double max_range_;
  bool lazy_;

  bool noise_enable_;
  double noise_subpixel_;
  double noise_baseline_;
  double noise_focal_;

  bool holes_enable_;
  std::string holes_topic_;
  int holes_window_;
  double holes_min_stddev_;
  double holes_max_dt_;

  std::mt19937 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};

  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> textures_;
  bool mask_valid_{false};
  std::vector<uint8_t> valid_mask_;
  std::vector<double> sum_;
  std::vector<double> sum_sq_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr texture_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr lazy_timer_;
};

}  // namespace rov_sim
