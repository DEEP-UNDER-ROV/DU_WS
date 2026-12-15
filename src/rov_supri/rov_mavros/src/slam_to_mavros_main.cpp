#include "rov_mavros/slam_to_mavros.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rov_mavros::SlamToMavros>());
  rclcpp::shutdown();
  return 0;
}
