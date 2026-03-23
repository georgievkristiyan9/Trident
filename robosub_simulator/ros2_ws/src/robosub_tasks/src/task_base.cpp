#include "robosub_tasks/task_base.hpp"

namespace robosub_tasks
{

TaskBase::TaskBase(
  rclcpp::Node::SharedPtr node,
  const std::string & task_name,
  uint8_t task_id)
: node_(node), task_name_(task_name), task_id_(task_id)
{
  status_pub_ = node_->create_publisher<robosub_interfaces::msg::TaskStatus>(
    "/robosub/tasks/" + task_name_ + "/status",
    rclcpp::QoS(10));

  vehicle_state_sub_ = node_->create_subscription<robosub_interfaces::msg::VehicleState>(
    "/bluerov2/vehicle_state", rclcpp::QoS(10),
    std::bind(&TaskBase::vehicleStateCallback, this, std::placeholders::_1));
}

void TaskBase::activate()
{
  if (state_ == robosub_interfaces::msg::TaskStatus::STATE_ACTIVE) return;

  state_ = robosub_interfaces::msg::TaskStatus::STATE_ACTIVE;
  activation_time_ = node_->now();
  criteria_met_.clear();
  current_score_ = 0;
  completion_percent_ = 0.0;

  RCLCPP_INFO(logger(), "[Task: %s] Activated", task_name_.c_str());

  auto period = std::chrono::duration<double>(1.0 / update_rate_hz_);
  update_timer_ = node_->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() { update(); });

  onActivate();
  publishStatus();
}

void TaskBase::update()
{
  if (state_ != robosub_interfaces::msg::TaskStatus::STATE_ACTIVE) return;

  double elapsed = (node_->now() - activation_time_).seconds();
  if (task_timeout_sec_ > 0 && elapsed > task_timeout_sec_) {
    RCLCPP_WARN(logger(), "[Task: %s] TIMEOUT after %.1fs", task_name_.c_str(), elapsed);
    timeout();
    return;
  }

  onUpdate();
  publishStatus();
}

void TaskBase::deactivate(bool success)
{
  if (update_timer_) {
    update_timer_->cancel();
    update_timer_.reset();
  }

  state_ = success
    ? robosub_interfaces::msg::TaskStatus::STATE_COMPLETED
    : robosub_interfaces::msg::TaskStatus::STATE_FAILED;

  RCLCPP_INFO(logger(), "[Task: %s] %s  score=%d",
    task_name_.c_str(), success ? "COMPLETED" : "FAILED", current_score_);

  onDeactivate();
  publishStatus();
}

void TaskBase::timeout()
{
  if (update_timer_) {
    update_timer_->cancel();
    update_timer_.reset();
  }
  state_ = robosub_interfaces::msg::TaskStatus::STATE_TIMEOUT;
  onDeactivate();
  publishStatus();
}

void TaskBase::reset()
{
  if (update_timer_) {
    update_timer_->cancel();
    update_timer_.reset();
  }
  state_ = robosub_interfaces::msg::TaskStatus::STATE_IDLE;
  current_score_ = 0;
  completion_percent_ = 0.0;
  criteria_met_.clear();
  onReset();
  publishStatus();
}

void TaskBase::addPoints(int32_t points, const std::string & criterion)
{
  current_score_ += points;
  markCriterion(criterion);
  RCLCPP_DEBUG(logger(), "[Task: %s] +%d pts: %s  total=%d",
    task_name_.c_str(), points, criterion.c_str(), current_score_);
}

void TaskBase::addPenalty(int32_t points, const std::string & reason)
{
  current_score_ -= points;
  RCLCPP_WARN(logger(), "[Task: %s] -%d pts penalty: %s  total=%d",
    task_name_.c_str(), points, reason.c_str(), current_score_);
}

void TaskBase::markCriterion(const std::string & criterion)
{
  for (const auto & c : criteria_met_) {
    if (c == criterion) return;
  }
  criteria_met_.push_back(criterion);
}

void TaskBase::vehicleStateCallback(const robosub_interfaces::msg::VehicleState::SharedPtr msg)
{
  vehicle_state_ = *msg;
}

void TaskBase::publishStatus()
{
  robosub_interfaces::msg::TaskStatus msg;
  msg.header.stamp = node_->now();
  msg.task_name    = task_name_;
  msg.task_id      = task_id_;
  msg.state        = state_;

  double elapsed = 0.0;
  if (state_ == robosub_interfaces::msg::TaskStatus::STATE_ACTIVE) {
    elapsed = (node_->now() - activation_time_).seconds();
  }
  msg.elapsed_time_sec    = static_cast<float>(elapsed);
  msg.time_remaining_sec  = (task_timeout_sec_ > 0)
    ? static_cast<float>(std::max(0.0, task_timeout_sec_ - elapsed))
    : -1.0f;

  msg.completion_percent  = static_cast<float>(completion_percent_);
  msg.points_earned       = current_score_;
  msg.points_possible     = max_score_;
  msg.criteria_met        = criteria_met_;

  status_pub_->publish(msg);
}

}  // namespace robosub_tasks
