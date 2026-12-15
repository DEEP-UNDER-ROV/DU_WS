#include "rov_mavros/message_rates.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rov_mavros::MessageRates>());
  rclcpp::shutdown();
  return 0;
}
