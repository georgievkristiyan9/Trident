#pragma once

#include "robosub_tasks/task_base.hpp"
#include <geometry_msgs/msg/point.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace robosub_tasks
{

/**
 * @brief GateTask — Start Gate Navigation
 *
 * Spawns a gate (two vertical poles + crossbar) and detects when the vehicle
 * passes through it. Rewards: clean pass, time bonus, penalises collision.
 *
 * Gate anatomy (top view):
 *
 *   Left Pole    Right Pole
 *       |              |
 *       |   passable   |
 *       |    region    |
 *       |              |
 *
 * Detection logic:
 *   - Track vehicle X progress relative to gate plane normal
 *   - Vehicle must cross gate plane within Y bounds of the gate opening
 *   - Collision: vehicle body overlaps with pole collision cylinder
 *
 * Scoring:
 *   - +40 : Gate crossed successfully (within opening)
 *   - +30 : Time bonus (if crossed in < time_bonus_threshold_sec)
 *   - -20 : Pole collision penalty (per collision, max -40)
 *   - +10 : Depth maintained within tolerance while crossing
 *
 * Published:
 *   /robosub/tasks/gate/status     (TaskStatus)
 *   /robosub/tasks/gate/markers    (visualization_msgs/MarkerArray for RViz)
 */
class GateTask : public TaskBase
{
public:
  explicit GateTask(rclcpp::Node::SharedPtr node, uint8_t task_id = 1);

  // Configuration (call before activate())
  void configure(
    double gate_x,      double gate_y,  double gate_z,
    double gate_width,  double gate_height,
    double gate_yaw_deg,
    double time_bonus_threshold_sec = 30.0);

protected:
  void onActivate()   override;
  void onUpdate()     override;
  void onDeactivate() override;
  void onReset()      override;

private:
  void spawnGateMarkers();
  void despawnMarkers();
  bool vehicleCrossedGate();
  bool vehicleCollidedWithPole();
  bool vehicleInGateOpening();

  // Geometry helpers
  double distanceToSegment(
    const geometry_msgs::msg::Point & p,
    const geometry_msgs::msg::Point & a,
    const geometry_msgs::msg::Point & b);

  // Gate geometry (world frame)
  double gate_x_{0.0};
  double gate_y_{0.0};
  double gate_z_{-1.5};       // Gate top (surface = 0, positive down = depth)
  double gate_width_{3.0};    // metres between pole centres
  double gate_height_{2.0};   // metres tall
  double gate_yaw_deg_{0.0};  // Gate heading

  // Pole positions derived from geometry
  geometry_msgs::msg::Point left_pole_pos_;
  geometry_msgs::msg::Point right_pole_pos_;

  // Pole collision radius
  double pole_radius_{0.05};

  // Scoring parameters
  double time_bonus_threshold_sec_{30.0};
  int    collision_count_{0};
  int    max_collision_penalty_{40};

  // Gate crossing state machine
  enum class CrossingState {
    WAITING_APPROACH,    // Vehicle not yet near gate
    APPROACHING,         // Vehicle is within detection range
    CROSSING,            // Vehicle is at gate plane
    CROSSED,             // Vehicle has crossed gate
    FAILED               // Timeout or too many collisions
  };
  CrossingState crossing_state_{CrossingState::WAITING_APPROACH};

  // Vehicle was behind gate plane at activation
  bool initial_side_recorded_{false};
  double initial_vehicle_dot_{0.0};  // Dot product with gate normal

  // Markers
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  int marker_id_base_{100};
};

}  // namespace robosub_tasks
