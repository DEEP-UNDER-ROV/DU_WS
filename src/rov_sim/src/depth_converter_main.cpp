#include "rov_sim/depth_converter.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rov_sim::DepthConverter>());
  rclcpp::shutdown();
  return 0;
}
