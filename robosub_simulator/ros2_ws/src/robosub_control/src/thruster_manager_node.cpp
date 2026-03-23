#include <rclcpp/rclcpp.hpp>
#include "robosub_control/thruster_manager.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robosub_control::ThrusterManager>());
  rclcpp::shutdown();
  return 0;
}
