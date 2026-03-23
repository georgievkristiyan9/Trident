#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <robosub_interfaces/msg/task_status.hpp>
#include <robosub_interfaces/msg/vehicle_state.hpp>

#include <string>
#include <functional>

namespace robosub_tasks
{

/**
 * @brief Abstract base class for all RoboSub task plugins.
 *
 * Each task plugin derives from TaskBase and implements:
 *   - onActivate()  : called once when task becomes active
 *   - onUpdate()    : called at task_update_rate_hz
 *   - onDeactivate(): called when task ends (success/fail/timeout)
 *   - onReset()     : called to restore initial state for re-run
 *
 * TaskBase handles:
 *   - Task state machine
 *   - Timing and timeout
 *   - Scoring framework
 *   - Publishing TaskStatus
 *   - Subscribing to vehicle state
 */
class TaskBase
{
public:
  using SharedPtr = std::shared_ptr<TaskBase>;

  explicit TaskBase(
    rclcpp::Node::SharedPtr node,
    const std::string & task_name,
    uint8_t task_id);

  virtual ~TaskBase() = default;

  // ----- Lifecycle -----
  void activate();
  void deactivate(bool success);
  void timeout();
  void reset();
  void update();

  // ----- Accessors -----
  const std::string & name()    const { return task_name_; }
  uint8_t             id()      const { return task_id_; }
  uint8_t             state()   const { return state_; }
  bool                isActive()const { return state_ == robosub_interfaces::msg::TaskStatus::STATE_ACTIVE; }
  int32_t             score()   const { return current_score_; }

  // Called by scoring system
  void addPenalty(int32_t points, const std::string & reason);
  void addPoints(int32_t points, const std::string & criterion);

protected:
  // --- Override in derived classes ---
  virtual void onActivate()   = 0;
  virtual void onUpdate()     = 0;
  virtual void onDeactivate() {}
  virtual void onReset()      = 0;

  // --- Scoring helpers ---
  void setMaxScore(int32_t max_score) { max_score_ = max_score; }
  void markCriterion(const std::string & criterion);
  void setCompletionPercent(double pct) { completion_percent_ = pct; }

  // --- Vehicle state ---
  const robosub_interfaces::msg::VehicleState & vehicleState() const { return vehicle_state_; }

  // --- Logging shortcut ---
  rclcpp::Logger logger() { return node_->get_logger(); }

  // Node handle for creating sub-publishers/subs in derived tasks
  rclcpp::Node::SharedPtr node_;

  // Task configuration (loaded from YAML by derived class)
  double task_timeout_sec_{120.0};
  double update_rate_hz_{20.0};

private:
  void publishStatus();
  void vehicleStateCallback(const robosub_interfaces::msg::VehicleState::SharedPtr msg);

  std::string task_name_;
  uint8_t     task_id_;
  uint8_t     state_{robosub_interfaces::msg::TaskStatus::STATE_IDLE};

  rclcpp::Publisher<robosub_interfaces::msg::TaskStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<robosub_interfaces::msg::VehicleState>::SharedPtr vehicle_state_sub_;
  rclcpp::TimerBase::SharedPtr update_timer_;

  robosub_interfaces::msg::VehicleState vehicle_state_;

  rclcpp::Time activation_time_;
  int32_t current_score_{0};
  int32_t max_score_{100};
  double  completion_percent_{0.0};
  std::vector<std::string> criteria_met_;
};

}  // namespace robosub_tasks
