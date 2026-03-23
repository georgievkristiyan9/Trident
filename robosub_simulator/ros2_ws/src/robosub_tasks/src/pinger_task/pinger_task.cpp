#include "robosub_tasks/pinger_task.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <cmath>

namespace robosub_tasks
{

PingerTask::PingerTask(rclcpp::Node::SharedPtr node, uint8_t task_id)
: TaskBase(node, "pinger", task_id),
  rng_(std::random_device{}()),
  dir_noise_(0.0, signal_noise_stddev_deg_),
  range_noise_(0.0, range_noise_stddev_m_)
{
  setMaxScore(100);
  task_timeout_sec_ = 300.0;

  pinger_pub_ = node_->create_publisher<robosub_interfaces::msg::PingerDirection>(
    "/pinger/direction", rclcpp::SensorDataQoS());

  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/robosub/tasks/pinger/markers", rclcpp::QoS(10).transient_local());

  pinger_pos_pub_ = node_->create_publisher<geometry_msgs::msg::PointStamped>(
    "/robosub/tasks/pinger/position_gt", rclcpp::QoS(10).transient_local());
}

void PingerTask::configure(
  double pinger_x, double pinger_y, double pinger_z,
  double frequency_hz, double localization_radius_m, double hold_time_sec)
{
  pinger_x_ = pinger_x;
  pinger_y_ = pinger_y;
  pinger_z_ = pinger_z;
  frequency_hz_ = frequency_hz;
  localization_radius_m_ = localization_radius_m;
  hold_time_sec_ = hold_time_sec;
  coarse_radius_m_ = localization_radius_m * 2.5;
}

void PingerTask::onActivate()
{
  pinger_state_ = PingerState::SEARCHING;
  signal_ever_detected_ = false;
  hold_start_time_ = 0.0;

  // Publish ground truth pinger position (for debugging/visualisation only)
  geometry_msgs::msg::PointStamped pt;
  pt.header.stamp    = node_->now();
  pt.header.frame_id = "world";
  pt.point.x = pinger_x_;
  pt.point.y = pinger_y_;
  pt.point.z = pinger_z_;
  pinger_pos_pub_->publish(pt);

  // Visualise pinger in RViz
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.header.stamp    = node_->now();
  m.header.frame_id = "world";
  m.ns   = "pinger";
  m.id   = 300;
  m.type = visualization_msgs::msg::Marker::SPHERE;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.position.x = pinger_x_;
  m.pose.position.y = pinger_y_;
  m.pose.position.z = pinger_z_;
  m.pose.orientation.w = 1.0;
  m.scale.x = 0.2; m.scale.y = 0.2; m.scale.z = 0.2;
  m.color.r = 0.0f; m.color.g = 0.8f; m.color.b = 0.8f; m.color.a = 0.6f;
  m.lifetime.sec = 0;
  arr.markers.push_back(m);

  // Localisation radius indicator
  visualization_msgs::msg::Marker ring;
  ring.header = m.header;
  ring.ns = "pinger";
  ring.id = 301;
  ring.type   = visualization_msgs::msg::Marker::CYLINDER;
  ring.action = visualization_msgs::msg::Marker::ADD;
  ring.pose.position = m.pose.position;
  ring.pose.orientation.w = 1.0;
  ring.scale.x = localization_radius_m_ * 2;
  ring.scale.y = localization_radius_m_ * 2;
  ring.scale.z = 0.05;
  ring.color.r = 0.0f; ring.color.g = 0.8f; ring.color.b = 0.8f; ring.color.a = 0.2f;
  ring.lifetime.sec = 0;
  arr.markers.push_back(ring);

  marker_pub_->publish(arr);

  RCLCPP_INFO(logger(), "PingerTask activated: pinger at (%.2f, %.2f, %.2f) freq=%.0fHz",
    pinger_x_, pinger_y_, pinger_z_, frequency_hz_);
}

void PingerTask::onUpdate()
{
  // Publish sensor data every update cycle
  publishPingerData();

  const auto & vs = vehicleState();
  double vx = vs.pose.position.x;
  double vy = vs.pose.position.y;
  double vz = vs.pose.position.z;

  double dist = std::sqrt(
    std::pow(vx - pinger_x_, 2) +
    std::pow(vy - pinger_y_, 2) +
    std::pow(vz - pinger_z_, 2));

  // Signal strength
  double max_range = 50.0;
  double signal_strength = std::max(0.0, 1.0 - (dist / max_range));
  bool signal_valid = signal_strength > 0.1;

  switch (pinger_state_) {
    case PingerState::SEARCHING:
      if (signal_valid) {
        pinger_state_ = PingerState::SIGNAL_DETECTED;
        addPoints(20, "signal_detected");
        RCLCPP_INFO(logger(), "PingerTask: Signal detected! Range estimate: %.1fm", dist);
      }
      break;

    case PingerState::SIGNAL_DETECTED:
      if (dist < coarse_radius_m_) {
        pinger_state_ = PingerState::COARSE_LOCALIZED;
        addPoints(30, "coarse_localized");
        setCompletionPercent(50.0);
        RCLCPP_INFO(logger(), "PingerTask: Coarse localisation (%.1fm from pinger)", dist);
      }
      break;

    case PingerState::COARSE_LOCALIZED:
      if (dist < localization_radius_m_) {
        pinger_state_ = PingerState::FINE_LOCALIZED;
        addPoints(30, "fine_localized");
        setCompletionPercent(75.0);
        RCLCPP_INFO(logger(), "PingerTask: Fine localisation achieved! (%.2fm)", dist);
      }
      break;

    case PingerState::FINE_LOCALIZED:
      if (dist < localization_radius_m_) {
        pinger_state_ = PingerState::HOLDING_POSITION;
        hold_start_time_ = node_->now().seconds();
        RCLCPP_INFO(logger(), "PingerTask: Holding position...");
      }
      break;

    case PingerState::HOLDING_POSITION: {
      if (dist > localization_radius_m_ * 1.5) {
        // Left the zone
        pinger_state_ = PingerState::FINE_LOCALIZED;
        RCLCPP_WARN(logger(), "PingerTask: Left hold zone, reacquiring...");
      } else {
        double held_time = node_->now().seconds() - hold_start_time_;
        setCompletionPercent(75.0 + 25.0 * (held_time / hold_time_sec_));
        if (held_time >= hold_time_sec_) {
          addPoints(20, "position_held");
          pinger_state_ = PingerState::COMPLETE;
          RCLCPP_INFO(logger(), "PingerTask: COMPLETE! Position held for %.1fs", held_time);
          deactivate(true);
        }
      }
      break;
    }

    case PingerState::COMPLETE:
      break;
  }
}

void PingerTask::publishPingerData()
{
  auto msg = computePingerSensorData();
  pinger_pub_->publish(msg);
}

robosub_interfaces::msg::PingerDirection PingerTask::computePingerSensorData()
{
  robosub_interfaces::msg::PingerDirection msg;
  msg.header.stamp    = node_->now();
  msg.header.frame_id = "base_link";
  msg.frequency_hz    = static_cast<float>(frequency_hz_);

  const auto & vs = vehicleState();
  double vx = vs.pose.position.x;
  double vy = vs.pose.position.y;
  double vz = vs.pose.position.z;

  // Vector from vehicle to pinger in world frame
  double dx = pinger_x_ - vx;
  double dy = pinger_y_ - vy;
  double dz = pinger_z_ - vz;
  double dist = std::sqrt(dx*dx + dy*dy + dz*dz);

  if (dist < 0.1) {
    msg.signal_strength = 1.0f;
    msg.detection_valid = true;
    msg.azimuth_deg     = 0.0f;
    msg.elevation_deg   = 0.0f;
    msg.estimated_range_m = 0.0f;
    return msg;
  }

  // Rotate to vehicle body frame using vehicle yaw
  double yaw_rad = vs.yaw_deg * M_PI / 180.0;
  double dx_body =  dx * std::cos(yaw_rad) + dy * std::sin(yaw_rad);
  double dy_body = -dx * std::sin(yaw_rad) + dy * std::cos(yaw_rad);
  double dz_body = dz;

  // True azimuth (bearing) and elevation
  double azimuth_true   = std::atan2(dy_body, dx_body) * 180.0 / M_PI;
  double horizontal_dist = std::sqrt(dx_body*dx_body + dy_body*dy_body);
  double elevation_true  = std::atan2(-dz_body, horizontal_dist) * 180.0 / M_PI;

  // Add noise
  double azimuth_noisy   = azimuth_true   + dir_noise_(rng_);
  double elevation_noisy = elevation_true + dir_noise_(rng_);
  double range_noisy     = dist + range_noise_(rng_);

  // Signal strength (1/r^2 with floor)
  double max_range = 50.0;
  double signal_strength = std::clamp(1.0 - std::pow(dist / max_range, 2), 0.0, 1.0);
  double snr_db = 20.0 * std::log10(signal_strength + 1e-6) + 40.0;

  msg.azimuth_deg       = static_cast<float>(azimuth_noisy);
  msg.elevation_deg     = static_cast<float>(elevation_noisy);
  msg.signal_strength   = static_cast<float>(signal_strength);
  msg.estimated_range_m = static_cast<float>(std::max(0.0, range_noisy));
  msg.snr_db            = static_cast<float>(snr_db);
  msg.detection_valid   = (snr_db > 10.0);

  // Simulate TDOA between hydrophones
  // Speed of sound in seawater ~ 1500 m/s
  const double sound_speed = 1500.0;
  std::array<double,3> dir_norm = {
    dx / dist, dy / dist, dz / dist
  };
  for (int i = 0; i < 4; ++i) {
    // TDOA = dot(hydrophone_position, wave_direction) / sound_speed
    double tdoa = (
      hydrophone_positions_[i][0] * dir_norm[0] +
      hydrophone_positions_[i][1] * dir_norm[1] +
      hydrophone_positions_[i][2] * dir_norm[2]
    ) / sound_speed * 1e6;   // microseconds
    msg.hydrophone_tdoa[i] = static_cast<float>(tdoa + dir_noise_(rng_) * 0.1);
  }

  return msg;
}

void PingerTask::onDeactivate()
{
  RCLCPP_INFO(logger(), "PingerTask deactivated in state %d", static_cast<int>(pinger_state_));
}

void PingerTask::onReset()
{
  pinger_state_         = PingerState::SEARCHING;
  signal_ever_detected_ = false;
  hold_start_time_      = 0.0;

  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.ns = "pinger";
  m.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(m);
  marker_pub_->publish(arr);
}

}  // namespace robosub_tasks
