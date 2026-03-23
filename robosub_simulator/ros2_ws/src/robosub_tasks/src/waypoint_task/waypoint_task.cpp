#include "robosub_tasks/waypoint_task.hpp"
#include <cmath>

namespace robosub_tasks
{

WaypointTask::WaypointTask(rclcpp::Node::SharedPtr node, uint8_t task_id)
: TaskBase(node, "waypoint", task_id)
{
  task_timeout_sec_ = 300.0;

  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/robosub/tasks/waypoint/markers", rclcpp::QoS(10).transient_local());

  path_pub_ = node_->create_publisher<nav_msgs::msg::Path>(
    "/robosub/tasks/waypoint/path", rclcpp::QoS(10).transient_local());
}

void WaypointTask::configure(
  const std::vector<Waypoint> & waypoints,
  double time_limit_sec)
{
  waypoints_    = waypoints;
  time_limit_sec_ = time_limit_sec;
  task_timeout_sec_ = time_limit_sec * 1.5;  // Allow 50% overtime

  setMaxScore(static_cast<int32_t>(waypoints_.size() * 25 + 35));
}

void WaypointTask::addWaypoint(const Waypoint & wp)
{
  waypoints_.push_back(wp);
  setMaxScore(static_cast<int32_t>(waypoints_.size() * 25 + 35));
}

void WaypointTask::onActivate()
{
  current_wp_index_  = 0;
  wp_enter_time_     = -1.0;
  wp_entered_        = false;
  waypoints_reached_ = 0;
  worst_precision_   = 0.0;

  spawnMarkers();
  publishPath();

  RCLCPP_INFO(logger(), "WaypointTask activated: %zu waypoints, time_limit=%.1fs",
    waypoints_.size(), time_limit_sec_);
}

void WaypointTask::onUpdate()
{
  if (waypoints_.empty()) {
    deactivate(false);
    return;
  }

  const auto & vs = vehicleState();
  double vx = vs.pose.position.x;
  double vy = vs.pose.position.y;
  double vz = vs.pose.position.z;

  const auto & wp = waypoints_[current_wp_index_];

  double dist = std::sqrt(
    std::pow(vx - wp.x, 2) +
    std::pow(vy - wp.y, 2) +
    std::pow(vz - wp.z, 2));

  double now_sec = node_->now().seconds();

  if (dist < wp.radius_m) {
    if (!wp_entered_) {
      wp_entered_    = true;
      wp_enter_time_ = now_sec;
      RCLCPP_DEBUG(logger(), "WaypointTask: Entered WP %d radius (dist=%.2fm)",
        current_wp_index_, dist);
    }

    double hold_elapsed = now_sec - wp_enter_time_;
    if (hold_elapsed >= wp.hold_time_sec) {
      // Waypoint reached!
      addPoints(20, "waypoint_" + std::to_string(current_wp_index_) + "_reached");

      if (dist < wp.radius_m * 0.5) {
        addPoints(5, "waypoint_" + std::to_string(current_wp_index_) + "_precision");
      }

      worst_precision_ = std::max(worst_precision_, dist);
      waypoints_reached_++;

      updateWaypointMarker(current_wp_index_, true, false);

      RCLCPP_INFO(logger(), "WaypointTask: WP %d/%zu REACHED (dist=%.2fm, held=%.1fs)",
        current_wp_index_ + 1, waypoints_.size(), dist, hold_elapsed);

      current_wp_index_++;
      wp_entered_    = false;
      wp_enter_time_ = -1.0;

      setCompletionPercent(100.0 * current_wp_index_ / waypoints_.size());

      if (current_wp_index_ >= (int)waypoints_.size()) {
        // All waypoints done!
        addPoints(20, "all_waypoints_complete");
        // (Time bonus evaluated from TaskBase elapsed - future improvement)
        RCLCPP_INFO(logger(), "WaypointTask: ALL WAYPOINTS COMPLETE! Score=%d", score());
        deactivate(true);
      } else {
        // Highlight next waypoint
        updateWaypointMarker(current_wp_index_, false, true);
      }
    }
  } else {
    // Left the radius
    if (wp_entered_) {
      wp_entered_    = false;
      wp_enter_time_ = -1.0;
      RCLCPP_DEBUG(logger(), "WaypointTask: Left WP %d radius", current_wp_index_);
    }
  }
}

void WaypointTask::onDeactivate()
{
  RCLCPP_INFO(logger(), "WaypointTask: %d/%zu waypoints reached",
    waypoints_reached_, waypoints_.size());
}

void WaypointTask::onReset()
{
  current_wp_index_  = 0;
  wp_entered_        = false;
  wp_enter_time_     = -1.0;
  waypoints_reached_ = 0;
  despawnMarkers();
}

void WaypointTask::spawnMarkers()
{
  visualization_msgs::msg::MarkerArray arr;

  for (int i = 0; i < (int)waypoints_.size(); ++i) {
    const auto & wp = waypoints_[i];

    // Sphere at waypoint centre
    visualization_msgs::msg::Marker sphere;
    sphere.header.stamp    = node_->now();
    sphere.header.frame_id = "world";
    sphere.ns   = "waypoint";
    sphere.id   = 500 + i * 3;
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.action = visualization_msgs::msg::Marker::ADD;
    sphere.pose.position.x = wp.x;
    sphere.pose.position.y = wp.y;
    sphere.pose.position.z = wp.z;
    sphere.pose.orientation.w = 1.0;
    sphere.scale.x = 0.3; sphere.scale.y = 0.3; sphere.scale.z = 0.3;
    // Active waypoint = white, future = grey
    if (i == 0) {
      sphere.color.r = 1.0f; sphere.color.g = 1.0f; sphere.color.b = 1.0f; sphere.color.a = 1.0f;
    } else {
      sphere.color.r = 0.5f; sphere.color.g = 0.5f; sphere.color.b = 0.5f; sphere.color.a = 0.6f;
    }
    sphere.lifetime.sec = 0;
    arr.markers.push_back(sphere);

    // Acceptance radius ring
    visualization_msgs::msg::Marker ring;
    ring.header = sphere.header;
    ring.ns = "waypoint";
    ring.id = 500 + i * 3 + 1;
    ring.type = visualization_msgs::msg::Marker::CYLINDER;
    ring.action = visualization_msgs::msg::Marker::ADD;
    ring.pose = sphere.pose;
    ring.scale.x = wp.radius_m * 2;
    ring.scale.y = wp.radius_m * 2;
    ring.scale.z = 0.05;
    ring.color = sphere.color;
    ring.color.a = 0.15f;
    ring.lifetime.sec = 0;
    arr.markers.push_back(ring);

    // Number text
    visualization_msgs::msg::Marker text;
    text.header = sphere.header;
    text.ns = "waypoint";
    text.id = 500 + i * 3 + 2;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position.x = wp.x;
    text.pose.position.y = wp.y;
    text.pose.position.z = wp.z + 0.5;
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.4;
    text.color.r = 1.0f; text.color.g = 1.0f; text.color.b = 1.0f; text.color.a = 1.0f;
    text.text = wp.label.empty()
      ? ("WP " + std::to_string(i + 1))
      : wp.label;
    text.lifetime.sec = 0;
    arr.markers.push_back(text);
  }

  marker_pub_->publish(arr);
}

void WaypointTask::updateWaypointMarker(int index, bool reached, bool active)
{
  const auto & wp = waypoints_[index];

  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.header.stamp    = node_->now();
  m.header.frame_id = "world";
  m.ns     = "waypoint";
  m.id     = 500 + index * 3;
  m.type   = visualization_msgs::msg::Marker::SPHERE;
  m.action = visualization_msgs::msg::Marker::MODIFY;
  m.pose.position.x = wp.x;
  m.pose.position.y = wp.y;
  m.pose.position.z = wp.z;
  m.pose.orientation.w = 1.0;
  m.scale.x = 0.3; m.scale.y = 0.3; m.scale.z = 0.3;

  if (reached) {
    m.color.r = 0.0f; m.color.g = 0.9f; m.color.b = 0.3f; m.color.a = 1.0f; // Green
  } else if (active) {
    m.color.r = 1.0f; m.color.g = 1.0f; m.color.b = 0.0f; m.color.a = 1.0f; // Yellow
  } else {
    m.color.r = 0.5f; m.color.g = 0.5f; m.color.b = 0.5f; m.color.a = 0.6f; // Grey
  }
  m.lifetime.sec = 0;
  arr.markers.push_back(m);
  marker_pub_->publish(arr);
}

void WaypointTask::despawnMarkers()
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker m;
  m.ns = "waypoint";
  m.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(m);
  marker_pub_->publish(arr);
}

void WaypointTask::publishPath()
{
  nav_msgs::msg::Path path;
  path.header.stamp    = node_->now();
  path.header.frame_id = "world";

  for (const auto & wp : waypoints_) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = wp.x;
    ps.pose.position.y = wp.y;
    ps.pose.position.z = wp.z;
    ps.pose.orientation.w = 1.0;
    path.poses.push_back(ps);
  }

  path_pub_->publish(path);
}

}  // namespace robosub_tasks
