#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <robosub_interfaces/msg/thruster_command.hpp>

#include <Eigen/Dense>
#include <vector>
#include <string>

namespace robosub_control
{

/**
 * @brief ThrusterManager
 *
 * Converts a 6-DOF Twist (cmd_vel) to per-thruster force commands using a
 * pre-computed Thrust Allocation Matrix (TAM) loaded from YAML config.
 *
 * The pseudo-inverse is used for redundancy resolution. Forces are saturated
 * to thruster limits before publishing.
 *
 * Subscribes: /<ns>/cmd_vel  (geometry_msgs/Twist)
 * Publishes:  /<ns>/thruster_commands  (robosub_interfaces/ThrusterCommand)
 */
class ThrusterManager : public rclcpp::Node
{
public:
  explicit ThrusterManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // ROS callbacks
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

  // Core allocation
  Eigen::VectorXd allocateThrust(const Eigen::VectorXd & wrench);
  Eigen::VectorXd saturateForces(const Eigen::VectorXd & forces);

  // Configuration loaders
  void loadThrusterConfig(const std::string & config_path);
  void computePseudoInverse();

  // Publishers / Subscribers
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<robosub_interfaces::msg::ThrusterCommand>::SharedPtr thruster_pub_;

  // Thruster allocation
  Eigen::MatrixXd tam_;          ///< Thrust Allocation Matrix (6 x n_thrusters)
  Eigen::MatrixXd tam_pinv_;     ///< Pseudo-inverse of TAM
  Eigen::VectorXd max_forces_;   ///< Per-thruster max positive force [N]
  Eigen::VectorXd min_forces_;   ///< Per-thruster min (negative) force [N]

  std::vector<std::string> thruster_names_;
  int n_thrusters_{6};

  // Parameters
  std::string vehicle_namespace_;
  std::string config_path_;
  double scale_surge_{1.0};
  double scale_sway_{1.0};
  double scale_heave_{1.0};
  double scale_roll_{1.0};
  double scale_pitch_{1.0};
  double scale_yaw_{1.0};
};

}  // namespace robosub_control
