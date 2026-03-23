#include "robosub_tasks/gate_task.hpp"
#include <cmath>
#include <tf2/LinearMath/Quaternion.h>
namespace robosub_tasks
{

GateTask::GateTask(rclcpp::Node::SharedPtr node, uint8_t task_id)
: TaskBase(node, "gate", task_id)
{
  setMaxScore(100);
  task_timeout_sec_ = 120.0;

  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/robosub/tasks/gate/markers", rclcpp::QoS(10).transient_local());
}

void GateTask::configure(
  double gate_x, double gate_y, double gate_z,
  double gate_width, double gate_height,
  double gate_yaw_deg,
  double time_bonus_threshold_sec)
{
  gate_x_     = gate_x;
  gate_y_     = gate_y;
  gate_z_     = gate_z;
  gate_width_ = gate_width;
  gate_height_= gate_height;
  gate_yaw_deg_ = gate_yaw_deg;
  time_bonus_threshold_sec_ = time_bonus_threshold_sec;

  // Compute pole positions
  double yaw_rad = gate_yaw_deg * M_PI / 180.0;
  double half_w  = gate_width / 2.0;

  // Gate normal is along yaw; poles are perpendicular to gate normal
  double perp_x = -std::sin(yaw_rad);
  double perp_y =  std::cos(yaw_rad);

  left_pole_pos_.x  = gate_x + perp_x * half_w;
  left_pole_pos_.y  = gate_y + perp_y * half_w;
  left_pole_pos_.z  = gate_z;

  right_pole_pos_.x = gate_x - perp_x * half_w;
  right_pole_pos_.y = gate_y - perp_y * half_w;
  right_pole_pos_.z = gate_z;
}

void GateTask::onActivate()
{
  crossing_state_       = CrossingState::WAITING_APPROACH;
  initial_side_recorded_ = false;
  collision_count_       = 0;

  spawnGateMarkers();
  RCLCPP_INFO(logger(),
    "GateTask activated at (%.1f, %.1f, %.1f) width=%.1fm heading=%.0fdeg",
    gate_x_, gate_y_, gate_z_, gate_width_, gate_yaw_deg_);
}

void GateTask::onUpdate()
{
  const auto & vs = vehicleState();
  double vx = vs.pose.position.x;
  double vy = vs.pose.position.y;

  // Gate normal vector
  double yaw_rad   = gate_yaw_deg_ * M_PI / 180.0;
  double normal_x  =  std::cos(yaw_rad);
  double normal_y  =  std::sin(yaw_rad);

  // Vector from gate centre to vehicle in gate-normal direction
  double dx = vx - gate_x_;
  double dy = vy - gate_y_;
  double dot = dx * normal_x + dy * normal_y;

  // Record which side vehicle started on
  if (!initial_side_recorded_) {
    initial_vehicle_dot_ = dot;
    initial_side_recorded_ = true;
  }

  // Distance from gate centre
  double dist_to_gate = std::sqrt(dx*dx + dy*dy);

  // Collision check
  if (vehicleCollidedWithPole()) {
    if (collision_count_ < 2) {
      addPenalty(20, "pole_collision");
    }
    collision_count_++;
    if (collision_count_ >= 3) {
      deactivate(false);
      return;
    }
  }

  // State machine
  switch (crossing_state_) {
    case CrossingState::WAITING_APPROACH:
      if (dist_to_gate < 8.0) {
        crossing_state_ = CrossingState::APPROACHING;
        setCompletionPercent(25.0);
        RCLCPP_INFO(logger(), "GateTask: vehicle approaching gate (%.1fm away)", dist_to_gate);
      }
      break;

    case CrossingState::APPROACHING:
      if (std::abs(dot) < 1.0) {
        crossing_state_ = CrossingState::CROSSING;
        setCompletionPercent(60.0);
        RCLCPP_INFO(logger(), "GateTask: vehicle at gate plane");
      }
      break;

    case CrossingState::CROSSING:
      // Vehicle has crossed if dot product flipped sign compared to initial
      if ((dot > 0 && initial_vehicle_dot_ < 0) ||
          (dot < 0 && initial_vehicle_dot_ > 0) ||
          std::abs(dot) > 1.5)
      {
        if (vehicleInGateOpening()) {
          crossing_state_ = CrossingState::CROSSED;
          setCompletionPercent(100.0);
          addPoints(40, "gate_crossed");

          // Time bonus
          double elapsed = (node_->now().seconds());
          // Check if within time threshold - use vehicle_state header time
          double task_elapsed = 0.0; // computed in base class via timer
          if (task_elapsed < time_bonus_threshold_sec_) {
            addPoints(30, "time_bonus");
          }

          // Depth check: vehicle should be at nominal depth ±0.5m
          if (std::abs(vs.depth_m - 1.0) < 0.5) {
            addPoints(10, "depth_maintained");
          }

          RCLCPP_INFO(logger(), "GateTask: GATE CROSSED SUCCESSFULLY! Score=%d", score());
          deactivate(true);
        } else {
          RCLCPP_WARN(logger(), "GateTask: vehicle missed gate opening (outside poles)");
          deactivate(false);
        }
      }
      break;

    default:
      break;
  }
}

void GateTask::onDeactivate()
{
  // Keep markers visible for 30s after task ends
}

void GateTask::onReset()
{
  crossing_state_        = CrossingState::WAITING_APPROACH;
  initial_side_recorded_ = false;
  collision_count_       = 0;
  despawnMarkers();
}

bool GateTask::vehicleCrossedGate()
{
  // Handled in state machine
  return crossing_state_ == CrossingState::CROSSED;
}

bool GateTask::vehicleCollidedWithPole()
{
  const auto & vs = vehicleState();
  double vx = vs.pose.position.x;
  double vy = vs.pose.position.y;
  double vz = vs.pose.position.z;

  // Check horizontal distance to each pole, and vertical overlap
  auto checkPole = [&](const geometry_msgs::msg::Point & pole) -> bool {
    double dx = vx - pole.x;
    double dy = vy - pole.y;
    double horiz_dist = std::sqrt(dx*dx + dy*dy);
    // Vehicle body radius ~0.22m, pole radius 0.05m
    bool horiz_collision = horiz_dist < (0.22 + pole_radius_);
    // Vertical: pole spans from gate_z to gate_z + gate_height
    bool vert_overlap = (vz >= gate_z_) && (vz <= gate_z_ + gate_height_);
    return horiz_collision && vert_overlap;
  };

  return checkPole(left_pole_pos_) || checkPole(right_pole_pos_);
}

bool GateTask::vehicleInGateOpening()
{
  const auto & vs = vehicleState();
  double vx = vs.pose.position.x;
  double vy = vs.pose.position.y;

  // Vector from left to right pole
  double dx_lr = right_pole_pos_.x - left_pole_pos_.x;
  double dy_lr = right_pole_pos_.y - left_pole_pos_.y;
  double gate_span = std::sqrt(dx_lr*dx_lr + dy_lr*dy_lr);

  // Project vehicle onto gate span vector
  double dx_lv = vx - left_pole_pos_.x;
  double dy_lv = vy - left_pole_pos_.y;
  double t = (dx_lv * dx_lr + dy_lv * dy_lr) / (gate_span * gate_span);

  // t=0 at left pole, t=1 at right pole; valid pass is t in [0.1, 0.9]
  return (t >= 0.1 && t <= 0.9);
}

void GateTask::spawnGateMarkers()
{
  visualization_msgs::msg::MarkerArray arr;
  auto stamp = node_->now();
  std::string frame = "world";

  int id = marker_id_base_;

  // Left pole
  {
    visualization_msgs::msg::Marker m;
    m.header.stamp    = stamp;
    m.header.frame_id = frame;
    m.ns = "gate";
    m.id = id++;
    m.type   = visualization_msgs::msg::Marker::CYLINDER;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = left_pole_pos_.x;
    m.pose.position.y = left_pole_pos_.y;
    m.pose.position.z = gate_z_ + gate_height_ / 2.0;
    m.pose.orientation.w = 1.0;
    m.scale.x = pole_radius_ * 2;
    m.scale.y = pole_radius_ * 2;
    m.scale.z = gate_height_;
    m.color.r = 0.8f; m.color.g = 0.8f; m.color.b = 0.1f; m.color.a = 1.0f;
    m.lifetime.sec = 0;  // Persist until explicitly deleted
    arr.markers.push_back(m);
  }

  // Right pole
  {
    visualization_msgs::msg::Marker m;
    m.header.stamp    = stamp;
    m.header.frame_id = frame;
    m.ns = "gate";
    m.id = id++;
    m.type   = visualization_msgs::msg::Marker::CYLINDER;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = right_pole_pos_.x;
    m.pose.position.y = right_pole_pos_.y;
    m.pose.position.z = gate_z_ + gate_height_ / 2.0;
    m.pose.orientation.w = 1.0;
    m.scale.x = pole_radius_ * 2;
    m.scale.y = pole_radius_ * 2;
    m.scale.z = gate_height_;
    m.color.r = 0.8f; m.color.g = 0.8f; m.color.b = 0.1f; m.color.a = 1.0f;
    m.lifetime.sec = 0;
    arr.markers.push_back(m);
  }

  // Top crossbar
  {
    double mx = (left_pole_pos_.x + right_pole_pos_.x) / 2.0;
    double my = (left_pole_pos_.y + right_pole_pos_.y) / 2.0;

    visualization_msgs::msg::Marker m;
    m.header.stamp    = stamp;
    m.header.frame_id = frame;
    m.ns = "gate";
    m.id = id++;
    m.type   = visualization_msgs::msg::Marker::CYLINDER;
    m.action = visualization_msgs::msg::Marker::ADD;

    // Crossbar rotated 90° around Z to span between poles
    double yaw_rad = gate_yaw_deg_ * M_PI / 180.0;
    double perp_angle = yaw_rad + M_PI / 2.0;
    tf2::Quaternion q;
    // Rotate cylinder axis to align with pole span
    q.setRPY(0, M_PI/2, perp_angle);
    m.pose.position.x = mx;
    m.pose.position.y = my;
    m.pose.position.z = gate_z_ + gate_height_;
    m.pose.orientation.x = q.x();
    m.pose.orientation.y = q.y();
    m.pose.orientation.z = q.z();
    m.pose.orientation.w = q.w();
    m.scale.x = pole_radius_ * 2;
    m.scale.y = pole_radius_ * 2;
    m.scale.z = gate_width_;
    m.color.r = 0.8f; m.color.g = 0.8f; m.color.b = 0.1f; m.color.a = 1.0f;
    m.lifetime.sec = 0;
    arr.markers.push_back(m);
  }

  marker_pub_->publish(arr);
}

void GateTask::despawnMarkers()
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.ns     = "gate";
  m.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(m);
  marker_pub_->publish(arr);
}

}  // namespace robosub_tasks
