#pragma once

#include "robosub_tasks/task_base.hpp"
#include <robosub_interfaces/msg/pinger_direction.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <random>

namespace robosub_tasks
{

/**
 * @brief PingerTask — Acoustic Pinger Localization
 *
 * Simulates an underwater acoustic pinger at a known position.
 * Publishes synthetic pinger sensor data (direction + intensity) with noise.
 *
 * The vehicle must:
 *   1. Lock onto the pinger signal (SNR > threshold)
 *   2. Navigate to within localization_radius of the pinger
 *   3. Maintain position for hold_time_sec
 *
 * Sensor simulation:
 *   - Direction computed from vehicle pose to pinger in body frame
 *   - Gaussian noise added to azimuth and elevation
 *   - Signal strength falls off as 1/r^2 (with multipath scattering)
 *   - TDOA (Time Difference of Arrival) between 4 simulated hydrophones
 *
 * Scoring:
 *   +20 : Signal detected
 *   +30 : Vehicle localised within coarse radius (5m)
 *   +30 : Vehicle localised within fine radius (2m)
 *   +20 : Vehicle held position for hold_time_sec
 */
class PingerTask : public TaskBase
{
public:
  explicit PingerTask(rclcpp::Node::SharedPtr node, uint8_t task_id = 3);

  void configure(
    double pinger_x, double pinger_y, double pinger_z,
    double frequency_hz           = 25000.0,
    double localization_radius_m  = 2.0,
    double hold_time_sec          = 5.0);

protected:
  void onActivate()   override;
  void onUpdate()     override;
  void onDeactivate() override;
  void onReset()      override;

private:
  void publishPingerData();
  robosub_interfaces::msg::PingerDirection computePingerSensorData();

  // Hydrophone positions in vehicle body frame (metres)
  // 4 hydrophones in a cross pattern around the vehicle
  static constexpr double HYDRO_SPACING = 0.15;
  const std::array<std::array<double,3>, 4> hydrophone_positions_{{
    {  HYDRO_SPACING, 0.0, 0.0 },
    { -HYDRO_SPACING, 0.0, 0.0 },
    { 0.0,  HYDRO_SPACING, 0.0 },
    { 0.0, -HYDRO_SPACING, 0.0 }
  }};

  // Pinger configuration
  double pinger_x_{5.0};
  double pinger_y_{5.0};
  double pinger_z_{-2.0};
  double frequency_hz_{25000.0};

  // Task thresholds
  double localization_radius_m_{2.0};
  double coarse_radius_m_{5.0};
  double hold_time_sec_{5.0};
  double signal_noise_stddev_deg_{3.0};
  double range_noise_stddev_m_{0.5};

  // State
  enum class PingerState {
    SEARCHING,
    SIGNAL_DETECTED,
    COARSE_LOCALIZED,
    FINE_LOCALIZED,
    HOLDING_POSITION,
    COMPLETE
  };
  PingerState pinger_state_{PingerState::SEARCHING};

  double hold_start_time_{0.0};
  bool   signal_ever_detected_{false};

  // Noise generator
  std::mt19937 rng_;
  std::normal_distribution<double> dir_noise_;
  std::normal_distribution<double> range_noise_;

  // Publishers
  rclcpp::Publisher<robosub_interfaces::msg::PingerDirection>::SharedPtr pinger_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pinger_pos_pub_;
};

}  // namespace robosub_tasks
