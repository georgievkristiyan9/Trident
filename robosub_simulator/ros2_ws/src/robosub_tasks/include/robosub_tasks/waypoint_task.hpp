#pragma once

#include "robosub_tasks/task_base.hpp"
#include <visualization_msgs/msg/marker_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <vector>
#include <string>

namespace robosub_tasks
{

/**
 * @brief WaypointTask — Navigation / Waypoint Challenge
 *
 * Loads a sequence of 3D waypoints and evaluates vehicle navigation accuracy
 * through each waypoint.
 *
 * Each waypoint is a target position in world frame.
 * Vehicle achieves waypoint when within waypoint_radius_m for at least
 * hold_time_sec continuously.
 *
 * Scoring:
 *   Per waypoint:
 *     +20 : Reached (within waypoint_radius_m)
 *     + 5 : Precision bonus (within waypoint_radius_m * 0.5)
 *   Global:
 *     +20 : All waypoints completed
 *     +15 : Under time limit
 *     Proportional partial credit for incomplete run
 *
 * The waypoint list is loaded from the task config YAML.
 */
class WaypointTask : public TaskBase
{
public:
  struct Waypoint {
    double x, y, z;          // World frame position
    double radius_m;          // Acceptance radius
    double hold_time_sec;     // Minimum time to hold at waypoint
    std::string label;        // Optional label
  };

  explicit WaypointTask(rclcpp::Node::SharedPtr node, uint8_t task_id = 5);

  void configure(
    const std::vector<Waypoint> & waypoints,
    double time_limit_sec = 120.0);

  void addWaypoint(const Waypoint & wp);

protected:
  void onActivate()   override;
  void onUpdate()     override;
  void onDeactivate() override;
  void onReset()      override;

private:
  void spawnMarkers();
  void updateWaypointMarker(int index, bool reached, bool active);
  void despawnMarkers();
  void publishPath();

  std::vector<Waypoint> waypoints_;
  int current_wp_index_{0};

  // Hold state
  double wp_enter_time_{-1.0};   // Time vehicle entered current waypoint radius
  bool   wp_entered_{false};

  // Stats
  double worst_precision_{0.0};  // Worst positional error at reached WPs
  int    waypoints_reached_{0};

  double time_limit_sec_{120.0};

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
};

}  // namespace robosub_tasks
