#include "robosub_tasks/slalom_task.hpp"
#include <cmath>

namespace robosub_tasks
{

SlalomTask::SlalomTask(rclcpp::Node::SharedPtr node, uint8_t task_id)
: TaskBase(node, "slalom", task_id)
{
  setMaxScore(120);
  task_timeout_sec_ = 180.0;

  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/robosub/tasks/slalom/markers", rclcpp::QoS(10).transient_local());
}

void SlalomTask::configure(
  double start_x, double start_y, double depth,
  int num_poles, double pole_spacing, double pole_offset,
  double time_bonus_threshold_sec)
{
  start_x_    = start_x;
  start_y_    = start_y;
  depth_      = depth;
  num_poles_  = num_poles;
  pole_spacing_  = pole_spacing;
  pole_offset_   = pole_offset;
  time_bonus_threshold_sec_ = time_bonus_threshold_sec;

  // Build pole array
  poles_.clear();
  for (int i = 0; i < num_poles_; ++i) {
    Pole p;
    p.x = start_x_ + (i + 1) * pole_spacing_;
    p.y = start_y_ + ((i % 2 == 0) ? pole_offset_ : -pole_offset_);
    p.z = depth_;
    // Vehicle must pass on the side opposite to the pole offset
    // If pole is at +Y offset, vehicle must pass on right (negative Y relative to pole)
    p.side = (i % 2 == 0) ? -1.0 : 1.0;
    poles_.push_back(p);
  }
}

void SlalomTask::onActivate()
{
  current_pole_index_ = 0;
  poles_passed_       = 0;
  wrong_side_count_   = 0;
  collision_count_    = 0;
  max_depth_error_    = 0.0;

  // Reset passed flags
  for (auto & p : poles_) {
    p.passed       = false;
    p.correct_side = false;
  }

  spawnMarkers();
  RCLCPP_INFO(logger(), "SlalomTask activated: %d poles starting at (%.1f, %.1f)",
    num_poles_, start_x_, start_y_);
}

void SlalomTask::onUpdate()
{
  const auto & vs = vehicleState();
  double vx = vs.pose.position.x;
  double vy = vs.pose.position.y;

  // Track depth deviation
  double depth_error = std::abs(vs.depth_m - std::abs(depth_));
  max_depth_error_ = std::max(max_depth_error_, depth_error);

  // Check collision with any pole
  for (int i = 0; i < (int)poles_.size(); ++i) {
    const auto & p = poles_[i];
    double dx = vx - p.x;
    double dy = vy - p.y;
    double dist = std::sqrt(dx*dx + dy*dy);
    if (dist < 0.27) {   // vehicle_radius + pole_radius
      addPenalty(15, "pole_collision_" + std::to_string(i));
      collision_count_++;
      RCLCPP_WARN(logger(), "SlalomTask: collision with pole %d", i);
    }
  }

  // Check sequential pole passing
  if (current_pole_index_ < (int)poles_.size()) {
    auto & next_pole = poles_[current_pole_index_];

    // Vehicle passes a pole when vx > pole.x (moved past it in X)
    if (vx > next_pole.x + 0.3) {
      int side_passed = vehiclePassedPoleSide(next_pole, vx, vy);
      next_pole.passed = true;

      if (side_passed == static_cast<int>(next_pole.side)) {
        next_pole.correct_side = true;
        addPoints(15, "pole_" + std::to_string(current_pole_index_) + "_correct");
        poles_passed_++;
        RCLCPP_INFO(logger(), "SlalomTask: Pole %d passed correctly (%d/%d)",
          current_pole_index_, poles_passed_, num_poles_);
      } else {
        addPenalty(10, "wrong_side_pole_" + std::to_string(current_pole_index_));
        wrong_side_count_++;
        RCLCPP_WARN(logger(), "SlalomTask: Pole %d wrong side!", current_pole_index_);
      }

      updateMarkerColor(current_pole_index_, next_pole.correct_side);
      current_pole_index_++;

      setCompletionPercent(100.0 * current_pole_index_ / num_poles_);

      // Check if all poles done
      if (current_pole_index_ >= num_poles_) {
        // Time bonus
        // (In production, compare elapsed against threshold from TaskBase)

        // Depth bonus
        if (max_depth_error_ < 0.5) {
          addPoints(10, "depth_maintained");
        }

        RCLCPP_INFO(logger(), "SlalomTask: All %d poles completed. Score=%d",
          num_poles_, score());
        deactivate(wrong_side_count_ < num_poles_);
      }
    }
  }
}

int SlalomTask::vehiclePassedPoleSide(const Pole & pole, double /*vx*/, double vy)
{
  // +1 if vehicle is to the right (+Y), -1 if to the left (-Y)
  return (vy > pole.y) ? 1 : -1;
}

void SlalomTask::onDeactivate()
{
  RCLCPP_INFO(logger(), "SlalomTask deactivated: %d/%d correct, %d wrong side",
    poles_passed_, num_poles_, wrong_side_count_);
}

void SlalomTask::onReset()
{
  current_pole_index_ = 0;
  poles_passed_       = 0;
  wrong_side_count_   = 0;
  collision_count_    = 0;
  despawnMarkers();
}

void SlalomTask::spawnMarkers()
{
  visualization_msgs::msg::MarkerArray arr;
  for (int i = 0; i < (int)poles_.size(); ++i) {
    const auto & p = poles_[i];
    visualization_msgs::msg::Marker m;
    m.header.stamp    = node_->now();
    m.header.frame_id = "world";
    m.ns   = "slalom";
    m.id   = 200 + i;
    m.type = visualization_msgs::msg::Marker::CYLINDER;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = p.x;
    m.pose.position.y = p.y;
    m.pose.position.z = p.z + pole_height_ / 2.0;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.10;
    m.scale.y = 0.10;
    m.scale.z = pole_height_;
    // Alternate blue/orange for visual distinction
    if (i % 2 == 0) {
      m.color.r = 0.1f; m.color.g = 0.4f; m.color.b = 0.9f; m.color.a = 1.0f;
    } else {
      m.color.r = 0.9f; m.color.g = 0.5f; m.color.b = 0.0f; m.color.a = 1.0f;
    }
    m.lifetime.sec = 0;
    arr.markers.push_back(m);
  }
  marker_pub_->publish(arr);
}

void SlalomTask::despawnMarkers()
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.ns = "slalom";
  m.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(m);
  marker_pub_->publish(arr);
}

void SlalomTask::updateMarkerColor(int pole_index, bool correct)
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.header.stamp    = node_->now();
  m.header.frame_id = "world";
  m.ns     = "slalom";
  m.id     = 200 + pole_index;
  m.type   = visualization_msgs::msg::Marker::CYLINDER;
  m.action = visualization_msgs::msg::Marker::MODIFY;
  const auto & p = poles_[pole_index];
  m.pose.position.x = p.x;
  m.pose.position.y = p.y;
  m.pose.position.z = p.z + pole_height_ / 2.0;
  m.pose.orientation.w = 1.0;
  m.scale.x = 0.10;
  m.scale.y = 0.10;
  m.scale.z = pole_height_;
  if (correct) {
    m.color.r = 0.0f; m.color.g = 0.9f; m.color.b = 0.2f; m.color.a = 1.0f; // Green
  } else {
    m.color.r = 0.9f; m.color.g = 0.1f; m.color.b = 0.1f; m.color.a = 1.0f; // Red
  }
  m.lifetime.sec = 0;
  arr.markers.push_back(m);
  marker_pub_->publish(arr);
}

}  // namespace robosub_tasks
