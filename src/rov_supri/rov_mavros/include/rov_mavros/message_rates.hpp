#pragma once

#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/message_interval.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <vector>

namespace rov_mavros
{

class MessageRates : public rclcpp::Node
{
public:
  explicit MessageRates(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void stateCallback(const mavros_msgs::msg::State::ConstSharedPtr msg);
  void requestRates();

  std::vector<int64_t> message_ids_;
  std::vector<double> message_rates_;
  int max_attempts_;

  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Client<mavros_msgs::srv::MessageInterval>::SharedPtr interval_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool connected_{false};
  bool pending_{false};
  int attempts_{0};
};

}  // namespace rov_mavros
