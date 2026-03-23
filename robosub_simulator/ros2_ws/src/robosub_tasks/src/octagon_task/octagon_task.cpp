#include "robosub_tasks/octagon_task.hpp"
#include <cmath>

namespace robosub_tasks
{

OctagonTask::OctagonTask(rclcpp::Node::SharedPtr node, uint8_t task_id)
: TaskBase(node, "octagon", task_id)
{
  setMaxScore(100);
  task_timeout_sec_ = 300.0;

  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/robosub/tasks/octagon/markers", rclcpp::QoS(10).transient_local());
}

void OctagonTask::configure(
  double octagon_x, double octagon_y,
  double circumradius_m, double surface_threshold_m)
{
  octagon_x_           = octagon_x;
  octagon_y_           = octagon_y;
  circumradius_m_      = circumradius_m;
  surface_threshold_m_ = surface_threshold_m;
  approach_radius_m_   = circumradius_m * 2.0;
}

void OctagonTask::onActivate()
{
  octagon_state_    = OctagonState::NAVIGATING;
  region_entry_time_ = 0.0;
  region_bonus_used_ = false;

  spawnOctagonMarker();
  RCLCPP_INFO(logger(), "OctagonTask activated at (%.2f, %.2f) radius=%.2fm",
    octagon_x_, octagon_y_, circumradius_m_);
}

void OctagonTask::onUpdate()
{
  const auto & vs = vehicleState();
  double vx    = vs.pose.position.x;
  double vy    = vs.pose.position.y;
  double depth = vs.depth_m;

  double horiz_dist = std::sqrt(
    std::pow(vx - octagon_x_, 2) + std::pow(vy - octagon_y_, 2));

  switch (octagon_state_) {
    case OctagonState::NAVIGATING:
      if (horiz_dist < approach_radius_m_) {
        octagon_state_     = OctagonState::IN_REGION;
        region_entry_time_ = node_->now().seconds();
        addPoints(20, "reached_platform_region");
        setCompletionPercent(30.0);
        RCLCPP_INFO(logger(), "OctagonTask: Entered platform region (%.1fm from centre)", horiz_dist);
      }
      break;

    case OctagonState::IN_REGION:
      if (depth < 1.0) {
        octagon_state_ = OctagonState::SURFACING;
        setCompletionPercent(60.0);
        RCLCPP_INFO(logger(), "OctagonTask: Vehicle ascending (depth=%.2fm)", depth);
      }
      break;

    case OctagonState::SURFACING:
      if (isSurfaced(depth)) {
        if (isInsideOctagon(vx, vy)) {
          octagon_state_ = OctagonState::SURFACED_INSIDE;
          addPoints(40, "surfaced_inside_octagon");
          setCompletionPercent(85.0);

          // Inner precision bonus
          if (isInsideOctagon(vx, vy, 0.5)) {
            addPoints(20, "precise_surface_centre");
          }

          // Time bonus: fast approach
          double time_in_region = node_->now().seconds() - region_entry_time_;
          if (time_in_region < 30.0) {
            addPoints(20, "fast_surface_bonus");
          }

          RCLCPP_INFO(logger(), "OctagonTask: SURFACED INSIDE OCTAGON! Score=%d", score());
          deactivate(true);
        } else {
          RCLCPP_WARN(logger(), "OctagonTask: Surfaced OUTSIDE octagon (%.2fm from centre)", horiz_dist);
          deactivate(false);
        }
      }
      break;

    case OctagonState::SURFACED_INSIDE:
    case OctagonState::COMPLETE:
      break;
  }
}

bool OctagonTask::isInsideOctagon(double x, double y, double radius_scale) const
{
  double dx = x - octagon_x_;
  double dy = y - octagon_y_;
  double r  = circumradius_m_ * radius_scale;

  // Regular octagon: test against 8 edge normals
  // For a regular octagon with circumradius R, the inradius is R*cos(pi/8)
  double inradius = r * std::cos(M_PI / 8.0);

  // Check that point is inside all 8 half-planes
  for (int i = 0; i < 8; ++i) {
    double angle = i * M_PI / 4.0;
    double nx = std::cos(angle);
    double ny = std::sin(angle);
    // Point dot normal must be <= inradius
    if (dx * nx + dy * ny > inradius) return false;
  }
  return true;
}

bool OctagonTask::isSurfaced(double depth) const
{
  return depth < surface_threshold_m_;
}

void OctagonTask::spawnOctagonMarker()
{
  visualization_msgs::msg::MarkerArray arr;

  // Octagon outline at surface
  visualization_msgs::msg::Marker m;
  m.header.stamp    = node_->now();
  m.header.frame_id = "world";
  m.ns   = "octagon";
  m.id   = 400;
  m.type = visualization_msgs::msg::Marker::LINE_STRIP;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.scale.x = 0.05;
  m.color.r = 1.0f; m.color.g = 0.4f; m.color.b = 0.0f; m.color.a = 1.0f;
  m.lifetime.sec = 0;

  for (int i = 0; i <= 8; ++i) {
    double angle = i * M_PI / 4.0;
    geometry_msgs::msg::Point pt;
    pt.x = octagon_x_ + circumradius_m_ * std::cos(angle);
    pt.y = octagon_y_ + circumradius_m_ * std::sin(angle);
    pt.z = 0.02;
    m.points.push_back(pt);
  }
  arr.markers.push_back(m);

  // Filled surface platform
  visualization_msgs::msg::Marker platform;
  platform.header = m.header;
  platform.ns   = "octagon";
  platform.id   = 401;
  platform.type = visualization_msgs::msg::Marker::CYLINDER;
  platform.action = visualization_msgs::msg::Marker::ADD;
  platform.pose.position.x = octagon_x_;
  platform.pose.position.y = octagon_y_;
  platform.pose.position.z = 0.0;
  platform.pose.orientation.w = 1.0;
  platform.scale.x = circumradius_m_ * 2;
  platform.scale.y = circumradius_m_ * 2;
  platform.scale.z = 0.02;
  platform.color.r = 1.0f; platform.color.g = 0.4f; platform.color.b = 0.0f;
  platform.color.a = 0.3f;
  platform.lifetime.sec = 0;
  arr.markers.push_back(platform);

  // Centre marker
  visualization_msgs::msg::Marker centre;
  centre.header = m.header;
  centre.ns = "octagon";
  centre.id = 402;
  centre.type = visualization_msgs::msg::Marker::SPHERE;
  centre.action = visualization_msgs::msg::Marker::ADD;
  centre.pose.position.x = octagon_x_;
  centre.pose.position.y = octagon_y_;
  centre.pose.position.z = 0.03;
  centre.pose.orientation.w = 1.0;
  centre.scale.x = 0.3; centre.scale.y = 0.3; centre.scale.z = 0.1;
  centre.color.r = 1.0f; centre.color.g = 1.0f; centre.color.b = 0.0f; centre.color.a = 1.0f;
  centre.lifetime.sec = 0;
  arr.markers.push_back(centre);

  marker_pub_->publish(arr);
}

void OctagonTask::despawnMarkers()
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.ns = "octagon";
  m.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(m);
  marker_pub_->publish(arr);
}

void OctagonTask::onDeactivate()
{
  RCLCPP_INFO(logger(), "OctagonTask deactivated in state %d", static_cast<int>(octagon_state_));
}

void OctagonTask::onReset()
{
  octagon_state_    = OctagonState::NAVIGATING;
  region_entry_time_ = 0.0;
  despawnMarkers();
}

}  // namespace robosub_tasks
