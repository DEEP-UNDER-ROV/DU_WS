#include "rov_mavros/message_rates.hpp"

#include <chrono>
#include <stdexcept>
#include <string>

namespace rov_mavros
{

MessageRates::MessageRates(const rclcpp::NodeOptions & options)
: Node("message_rates", options)
{
  message_ids_ = declare_parameter<std::vector<int64_t>>("stream.message_ids", {27, 30, 32});
  message_rates_ = declare_parameter<std::vector<double>>("stream.rates", {100.0, 50.0, 30.0});
  max_attempts_ = declare_parameter<int>("stream.max_attempts", 5);
  const auto state_topic = declare_parameter<std::string>("mavros.state_topic", "/mavros/state");
  const auto interval_service = declare_parameter<std::string>(
    "mavros.message_interval_service", "/mavros/set_message_interval");

  if (message_ids_.size() != message_rates_.size()) {
    throw std::invalid_argument("stream.message_ids and stream.rates must have the same size");
  }

  state_sub_ = create_subscription<mavros_msgs::msg::State>(
    state_topic, 10,
    [this](const mavros_msgs::msg::State::ConstSharedPtr msg) {stateCallback(msg);});
  interval_client_ = create_client<mavros_msgs::srv::MessageInterval>(interval_service);
  timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {requestRates();});
}

void MessageRates::stateCallback(const mavros_msgs::msg::State::ConstSharedPtr msg)
{
  // the flight controller forgets message rates on reboot, so ask again on every new connection
  if (msg->connected && !connected_) {
    pending_ = true;
    attempts_ = 0;
  }
  connected_ = msg->connected;
}

void MessageRates::requestRates()
{
  if (!pending_ || !interval_client_->service_is_ready()) {
    return;
  }
  pending_ = false;
  if (++attempts_ > max_attempts_) {
    RCLCPP_ERROR(get_logger(), "flight controller kept rejecting message rates, giving up");
    return;
  }

  for (size_t i = 0; i < message_ids_.size(); ++i) {
    auto request = std::make_shared<mavros_msgs::srv::MessageInterval::Request>();
    request->message_id = static_cast<uint32_t>(message_ids_[i]);
    request->message_rate = static_cast<float>(message_rates_[i]);
    interval_client_->async_send_request(
      request,
      [this, request](rclcpp::Client<mavros_msgs::srv::MessageInterval>::SharedFuture future) {
        if (future.get()->success) {
          RCLCPP_INFO(get_logger(), "message %u at %.0f Hz", request->message_id, request->message_rate);
        } else {
          RCLCPP_WARN(get_logger(), "flight controller rejected rate for message %u, retrying", request->message_id);
          pending_ = true;
        }
      });
  }
}

}  // namespace rov_mavros
