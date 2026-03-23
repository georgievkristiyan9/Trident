#include <rclcpp/rclcpp.hpp>
#include "robosub_control/depth_heading_controller.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robosub_control::DepthHeadingController>());
  rclcpp::shutdown();
  return 0;
}
