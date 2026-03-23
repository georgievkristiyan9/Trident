#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float32.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <robosub_control/pid_controller.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

namespace robosub_control
{

/**
 * @brief DepthHeadingController
 *
 * Stabilization controller that automatically holds depth and heading while
 * passing through manual surge/sway/yaw commands from teleoperation or autonomy.
 *
 * Modes:
 *  - PASSTHROUGH:  No stabilization, direct wrench forwarding
 *  - DEPTH_HOLD:   Maintains depth, passes through other DOFs
 *  - HEADING_HOLD: Maintains yaw, passes through other DOFs
 *  - FULL_HOLD:    Holds depth and heading simultaneously
 *
 * Subscribes:
 *   /<ns>/cmd_vel_raw          - Raw velocity commands (teleop / autonomy)
 *   /<ns>/imu/data             - IMU for orientation feedback
 *   /<ns>/depth                - Depth sensor feedback
 *   /<ns>/setpoints/depth      - Target depth (Float32, metres)
 *   /<ns>/setpoints/heading    - Target heading (Float32, degrees)
 *
 * Publishes:
 *   /<ns>/cmd_vel              - Stabilized velocity commands -> ThrusterManager
 */
class DepthHeadingController : public rclcpp::Node
{
public:
  explicit DepthHeadingController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  enum class ControlMode {
    PASSTHROUGH  = 0,
    DEPTH_HOLD   = 1,
    HEADING_HOLD = 2,
    FULL_HOLD    = 3
  };

  void rawCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void depthCallback(const std_msgs::msg::Float32::SharedPtr msg);
  void depthSetpointCallback(const std_msgs::msg::Float32::SharedPtr msg);
  void headingSetpointCallback(const std_msgs::msg::Float32::SharedPtr msg);

  void controlLoop();

  double wrapAngle180(double angle_deg);

  // Subscriptions
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr raw_cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr depth_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr depth_sp_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr heading_sp_sub_;

  // Publisher
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

  // Timer
  rclcpp::TimerBase::SharedPtr control_timer_;

  // PID controllers
  PIDController depth_pid_;
  PIDController heading_pid_;
  PIDController roll_pid_;
  PIDController pitch_pid_;

  // State
  geometry_msgs::msg::Twist raw_cmd_;
  double current_depth_{0.0};
  double current_roll_{0.0};
  double current_pitch_{0.0};
  double current_yaw_{0.0};
  double depth_setpoint_{1.0};   // Default: 1 metre depth
  double heading_setpoint_{0.0}; // Default: north

  ControlMode mode_{ControlMode::FULL_HOLD};
  rclcpp::Time last_imu_time_;
  bool imu_received_{false};
};

}  // namespace robosub_control
