#include "rov_sim/imu_converter.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rov_sim::ImuConverter>());
  rclcpp::shutdown();
  return 0;
}
