#include <rclcpp/rclcpp.hpp>
#include "robosub_simulation/mission_manager.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robosub_simulation::MissionManager>());
  rclcpp::shutdown();
  return 0;
}
