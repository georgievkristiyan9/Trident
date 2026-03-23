#pragma once

#include "robosub_tasks/task_base.hpp"
#include <visualization_msgs/msg/marker_array.hpp>
#include <vector>

namespace robosub_tasks
{

/**
 * @brief SlalomTask — Slalom Navigation
 *
 * Spawns N alternating vertical poles that the vehicle must navigate between.
 * The vehicle must pass each pole on the correct alternating side.
 *
 * Layout example (top view, vehicle travels in +X):
 *
 *   P1         P3         P5
 *      P2         P4
 *
 * Vehicle path:
 *   Start -> right of P1 -> left of P2 -> right of P3 -> ... -> Finish
 *
 * Scoring:
 *   +15 per pole passed on correct side
 *   +20 time bonus (if completion time < time_bonus_threshold_sec)
 *   -10 per pole passed on wrong side
 *   -15 per pole collision
 *   Depth maintained ±0.5m throughout: +10
 */
class SlalomTask : public TaskBase
{
public:
  explicit SlalomTask(rclcpp::Node::SharedPtr node, uint8_t task_id = 2);

  void configure(
    double start_x, double start_y, double depth,
    int    num_poles,
    double pole_spacing,       // metres between poles in X
    double pole_offset,        // Y offset from centreline
    double time_bonus_threshold_sec = 60.0);

protected:
  void onActivate()   override;
  void onUpdate()     override;
  void onDeactivate() override;
  void onReset()      override;

private:
  struct Pole {
    double x, y, z;
    double side;          // +1 = vehicle must pass on right (positive Y), -1 = left
    bool   passed{false};
    bool   correct_side{false};
  };

  bool checkPolePassed(const Pole & pole, double vx, double vy);
  int  vehiclePassedPoleSide(const Pole & pole, double vx, double vy);
  void spawnMarkers();
  void despawnMarkers();
  void updateMarkerColor(int pole_index, bool correct);

  std::vector<Pole> poles_;
  int current_pole_index_{0};
  int poles_passed_{0};
  int wrong_side_count_{0};
  int collision_count_{0};
  double max_depth_error_{0.0};

  double start_x_{0.0};
  double start_y_{0.0};
  double depth_{-1.5};
  int    num_poles_{6};
  double pole_spacing_{2.5};
  double pole_offset_{1.5};
  double pole_height_{2.0};
  double time_bonus_threshold_sec_{60.0};

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace robosub_tasks
