#pragma once

#include "robosub_tasks/task_base.hpp"
#include <visualization_msgs/msg/marker_array.hpp>

namespace robosub_tasks
{

/**
 * @brief OctagonTask — Octagon Platform Surface Task
 *
 * Spawns an octagonal surface platform.
 * The vehicle must navigate to the platform and surface inside it.
 *
 * Detection:
 *   - "Surfacing" = vehicle depth < surface_threshold_m (nearly at water surface)
 *   - "Inside octagon" = vehicle XY position within octagon boundary
 *
 * Scoring:
 *   +20 : Reached platform region at depth (within 5m XY radius)
 *   +40 : Surfaced inside octagon
 *   +20 : Surfaced within inner 50% of octagon (more precise)
 *   +20 : Surfaced within 30 seconds of entering region
 *
 * Task config YAML keys:
 *   octagon_x, octagon_y (surface position)
 *   octagon_circumradius_m  (radius of circumscribed circle, default 2.5m)
 *   surface_threshold_m     (depth at which "surfaced" is detected, default 0.15m)
 */
class OctagonTask : public TaskBase
{
public:
  explicit OctagonTask(rclcpp::Node::SharedPtr node, uint8_t task_id = 4);

  void configure(
    double octagon_x, double octagon_y,
    double circumradius_m      = 2.5,
    double surface_threshold_m = 0.15);

protected:
  void onActivate()   override;
  void onUpdate()     override;
  void onDeactivate() override;
  void onReset()      override;

private:
  bool isInsideOctagon(double x, double y, double radius_scale = 1.0) const;
  bool isSurfaced(double depth) const;
  void spawnOctagonMarker();
  void despawnMarkers();

  double octagon_x_{0.0};
  double octagon_y_{0.0};
  double circumradius_m_{2.5};
  double surface_threshold_m_{0.15};
  double approach_radius_m_{5.0};  // Outer detection radius

  enum class OctagonState {
    NAVIGATING,          // Vehicle not yet near platform
    IN_REGION,           // Vehicle within approach_radius
    SURFACING,           // Vehicle ascending toward surface
    SURFACED_INSIDE,     // Vehicle at surface inside octagon
    COMPLETE
  };
  OctagonState octagon_state_{OctagonState::NAVIGATING};

  double region_entry_time_{0.0};
  bool   region_bonus_used_{false};

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace robosub_tasks
