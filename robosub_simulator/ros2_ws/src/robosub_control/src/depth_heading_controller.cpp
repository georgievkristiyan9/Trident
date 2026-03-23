#include "robosub_control/depth_heading_controller.hpp"
#include <tf2/utils.h>

namespace robosub_control
{

DepthHeadingController::DepthHeadingController(const rclcpp::NodeOptions & options)
: Node("depth_heading_controller", options),
  depth_pid_("depth"),
  heading_pid_("heading"),
  roll_pid_("roll"),
  pitch_pid_("pitch")
{
  // Declare PID parameters
  declare_parameter("depth_pid.kp",  2.5);
  declare_parameter("depth_pid.ki",  0.1);
  declare_parameter("depth_pid.kd",  0.8);

  declare_parameter("heading_pid.kp",  1.2);
  declare_parameter("heading_pid.ki",  0.05);
  declare_parameter("heading_pid.kd",  0.3);

  declare_parameter("roll_pid.kp",  1.5);
  declare_parameter("roll_pid.ki",  0.0);
  declare_parameter("roll_pid.kd",  0.2);

  declare_parameter("pitch_pid.kp",  1.5);
  declare_parameter("pitch_pid.ki",  0.0);
  declare_parameter("pitch_pid.kd",  0.2);

  declare_parameter("control_rate_hz",     50.0);
  declare_parameter("depth_hold_enabled",  true);
  declare_parameter("heading_hold_enabled", true);
  declare_parameter("roll_hold_enabled",   true);
  declare_parameter("pitch_hold_enabled",  true);
  declare_parameter("default_depth_m",     1.0);
  declare_parameter("default_heading_deg", 0.0);

  // Configure PIDs
  depth_pid_.setGains(
    get_parameter("depth_pid.kp").as_double(),
    get_parameter("depth_pid.ki").as_double(),
    get_parameter("depth_pid.kd").as_double());
  depth_pid_.setOutputLimits(-1.0, 1.0);
  depth_pid_.setIntegralLimit(0.5);

  heading_pid_.setGains(
    get_parameter("heading_pid.kp").as_double(),
    get_parameter("heading_pid.ki").as_double(),
    get_parameter("heading_pid.kd").as_double());
  heading_pid_.setOutputLimits(-1.0, 1.0);
  heading_pid_.setIntegralLimit(0.3);

  roll_pid_.setGains(
    get_parameter("roll_pid.kp").as_double(),
    get_parameter("roll_pid.ki").as_double(),
    get_parameter("roll_pid.kd").as_double());
  roll_pid_.setOutputLimits(-0.5, 0.5);

  pitch_pid_.setGains(
    get_parameter("pitch_pid.kp").as_double(),
    get_parameter("pitch_pid.ki").as_double(),
    get_parameter("pitch_pid.kd").as_double());
  pitch_pid_.setOutputLimits(-0.5, 0.5);

  depth_setpoint_   = get_parameter("default_depth_m").as_double();
  heading_setpoint_ = get_parameter("default_heading_deg").as_double();

  // Build control mode from params
  bool depth_hold   = get_parameter("depth_hold_enabled").as_bool();
  bool heading_hold = get_parameter("heading_hold_enabled").as_bool();
  if (depth_hold && heading_hold) {
    mode_ = ControlMode::FULL_HOLD;
  } else if (depth_hold) {
    mode_ = ControlMode::DEPTH_HOLD;
  } else if (heading_hold) {
    mode_ = ControlMode::HEADING_HOLD;
  } else {
    mode_ = ControlMode::PASSTHROUGH;
  }

  // Subscriptions
  raw_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_raw", rclcpp::QoS(10),
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) { raw_cmd_ = *msg; });

  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "imu/data", rclcpp::SensorDataQoS(),
    std::bind(&DepthHeadingController::imuCallback, this, std::placeholders::_1));

  depth_sub_ = create_subscription<std_msgs::msg::Float32>(
    "depth", rclcpp::QoS(10),
    std::bind(&DepthHeadingController::depthCallback, this, std::placeholders::_1));

  depth_sp_sub_ = create_subscription<std_msgs::msg::Float32>(
    "setpoints/depth", rclcpp::QoS(10),
    std::bind(&DepthHeadingController::depthSetpointCallback, this, std::placeholders::_1));

  heading_sp_sub_ = create_subscription<std_msgs::msg::Float32>(
    "setpoints/heading", rclcpp::QoS(10),
    std::bind(&DepthHeadingController::headingSetpointCallback, this, std::placeholders::_1));

  // Publisher
  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(
    "cmd_vel", rclcpp::QoS(10));

  // Control timer
  double rate_hz = get_parameter("control_rate_hz").as_double();
  auto period = std::chrono::duration<double>(1.0 / rate_hz);
  control_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&DepthHeadingController::controlLoop, this));

  RCLCPP_INFO(get_logger(),
    "DepthHeadingController started. Mode: %d  depth_sp=%.2fm  heading_sp=%.1fdeg",
    static_cast<int>(mode_), depth_setpoint_, heading_setpoint_);
}

void DepthHeadingController::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  tf2::Quaternion q(
    msg->orientation.x,
    msg->orientation.y,
    msg->orientation.z,
    msg->orientation.w);

  tf2::Matrix3x3 mat(q);
  double roll, pitch, yaw;
  mat.getRPY(roll, pitch, yaw);

  current_roll_  = roll  * 180.0 / M_PI;
  current_pitch_ = pitch * 180.0 / M_PI;
  current_yaw_   = yaw   * 180.0 / M_PI;
  imu_received_  = true;
}

void DepthHeadingController::depthCallback(const std_msgs::msg::Float32::SharedPtr msg)
{
  current_depth_ = msg->data;
}

void DepthHeadingController::depthSetpointCallback(const std_msgs::msg::Float32::SharedPtr msg)
{
  depth_setpoint_ = msg->data;
  depth_pid_.reset();
  RCLCPP_DEBUG(get_logger(), "Depth setpoint updated to %.2f m", depth_setpoint_);
}

void DepthHeadingController::headingSetpointCallback(const std_msgs::msg::Float32::SharedPtr msg)
{
  heading_setpoint_ = msg->data;
  heading_pid_.reset();
  RCLCPP_DEBUG(get_logger(), "Heading setpoint updated to %.1f deg", heading_setpoint_);
}

void DepthHeadingController::controlLoop()
{
  static rclcpp::Time last_time = now();
  rclcpp::Time current_time = now();
  double dt = (current_time - last_time).seconds();
  last_time = current_time;

  if (dt <= 0.0 || dt > 1.0) return;

  geometry_msgs::msg::Twist output = raw_cmd_;

  if (mode_ == ControlMode::DEPTH_HOLD || mode_ == ControlMode::FULL_HOLD) {
    double depth_error = depth_setpoint_ - current_depth_;
    double heave_cmd = depth_pid_.update(depth_error, dt);
    // Override heave only if operator is not actively commanding it
    if (std::abs(raw_cmd_.linear.z) < 0.05) {
      output.linear.z = heave_cmd;
    }
  }

  if (mode_ == ControlMode::HEADING_HOLD || mode_ == ControlMode::FULL_HOLD) {
    if (imu_received_) {
      double yaw_error = wrapAngle180(heading_setpoint_ - current_yaw_);
      double yaw_cmd = heading_pid_.update(yaw_error, dt);
      // Override yaw only if operator not actively commanding
      if (std::abs(raw_cmd_.angular.z) < 0.05) {
        output.angular.z = yaw_cmd;
      }
    }
  }

  // Roll and pitch stabilization (always active unless overridden)
  if (imu_received_ && get_parameter("roll_hold_enabled").as_bool()) {
    double roll_error = 0.0 - current_roll_;
    output.angular.x = roll_pid_.update(roll_error, dt);
  }
  if (imu_received_ && get_parameter("pitch_hold_enabled").as_bool()) {
    double pitch_error = 0.0 - current_pitch_;
    output.angular.y = pitch_pid_.update(pitch_error, dt);
  }

  cmd_vel_pub_->publish(output);
}

double DepthHeadingController::wrapAngle180(double angle_deg)
{
  while (angle_deg >  180.0) angle_deg -= 360.0;
  while (angle_deg < -180.0) angle_deg += 360.0;
  return angle_deg;
}

}  // namespace robosub_control

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(robosub_control::DepthHeadingController)
