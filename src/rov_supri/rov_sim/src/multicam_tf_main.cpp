#include "rov_sim/multicam_tf.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rov_sim::MulticamTf>());
  rclcpp::shutdown();
  return 0;
}
