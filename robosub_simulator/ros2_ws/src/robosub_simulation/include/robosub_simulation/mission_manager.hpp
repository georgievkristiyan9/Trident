#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <robosub_interfaces/msg/mission_state.hpp>
#include <robosub_interfaces/msg/task_status.hpp>
#include <robosub_interfaces/msg/score.hpp>
#include <robosub_interfaces/srv/set_mission.hpp>
#include <robosub_interfaces/srv/spawn_task.hpp>
#include <robosub_interfaces/action/run_mission.hpp>

#include "robosub_tasks/task_base.hpp"
#include "robosub_tasks/gate_task.hpp"
#include "robosub_tasks/slalom_task.hpp"
#include "robosub_tasks/pinger_task.hpp"
#include "robosub_tasks/octagon_task.hpp"
#include "robosub_tasks/waypoint_task.hpp"

#include <yaml-cpp/yaml.h>
#include <vector>
#include <memory>
#include <string>
#include <unordered_map>

namespace robosub_simulation
{

/**
 * @brief MissionManager
 *
 * Central coordinator for the RoboSub simulator.
 * Loads mission YAML, spawns task plugins, sequences task execution,
 * and drives the scoring system.
 *
 * ROS2 interfaces:
 *   Services:
 *     /robosub/set_mission     (SetMission)   - Load mission from YAML
 *     /robosub/spawn_task      (SpawnTask)    - Spawn a single task
 *   Actions:
 *     /robosub/run_mission     (RunMission)   - Execute full mission
 *   Publishers:
 *     /robosub/mission_state   (MissionState)
 *     /robosub/score           (Score)
 *   Subscribers:
 *     /robosub/tasks/{name}/status  (TaskStatus)   - From each task node
 */
class MissionManager : public rclcpp::Node
{
public:
  using RunMissionAction = robosub_interfaces::action::RunMission;
  using GoalHandleRunMission = rclcpp_action::ServerGoalHandle<RunMissionAction>;

  explicit MissionManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // ----- Mission Loading -----
  bool loadMissionFromYAML(const std::string & yaml_path);
  robosub_tasks::TaskBase::SharedPtr createTask(const std::string & task_name, uint8_t id);
  void configureTaskFromYAML(
    robosub_tasks::TaskBase::SharedPtr task,
    const std::string & task_name,
    const YAML::Node & task_config);

  // ----- Task Sequencing -----
  void activateNextTask();
  void onTaskStatusUpdate(const robosub_interfaces::msg::TaskStatus::SharedPtr msg);
  void completeMission(bool success, const std::string & reason);

  // ----- Service Callbacks -----
  void handleSetMission(
    const std::shared_ptr<robosub_interfaces::srv::SetMission::Request> req,
    std::shared_ptr<robosub_interfaces::srv::SetMission::Response> res);

  void handleSpawnTask(
    const std::shared_ptr<robosub_interfaces::srv::SpawnTask::Request> req,
    std::shared_ptr<robosub_interfaces::srv::SpawnTask::Response> res);

  // ----- Action Callbacks -----
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const RunMissionAction::Goal> goal);

  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleRunMission> handle);

  void handleAccepted(const std::shared_ptr<GoalHandleRunMission> handle);
  void executeMissionAction(const std::shared_ptr<GoalHandleRunMission> handle);

  // ----- Scoring -----
  void updateScore();
  void publishScore();
  void publishMissionState();

  // ----- Publishers -----
  rclcpp::Publisher<robosub_interfaces::msg::MissionState>::SharedPtr mission_state_pub_;
  rclcpp::Publisher<robosub_interfaces::msg::Score>::SharedPtr         score_pub_;

  // ----- Services -----
  rclcpp::Service<robosub_interfaces::srv::SetMission>::SharedPtr set_mission_srv_;
  rclcpp::Service<robosub_interfaces::srv::SpawnTask>::SharedPtr  spawn_task_srv_;

  // ----- Action server -----
  rclcpp_action::Server<RunMissionAction>::SharedPtr run_mission_server_;

  // ----- Task subscriptions -----
  std::vector<rclcpp::Subscription<robosub_interfaces::msg::TaskStatus>::SharedPtr> task_status_subs_;

  // ----- Mission state -----
  std::vector<robosub_tasks::TaskBase::SharedPtr> tasks_;
  std::vector<std::string> task_names_;
  int  current_task_index_{-1};
  bool mission_active_{false};
  std::string mission_name_;

  rclcpp::Time mission_start_time_;
  int32_t total_score_{0};
  int32_t max_score_{0};
  std::vector<int32_t> task_scores_;
  std::vector<std::string> completed_tasks_;
  std::vector<std::string> failed_tasks_;

  robosub_interfaces::msg::TaskStatus latest_task_status_;

  rclcpp::TimerBase::SharedPtr status_timer_;
  std::shared_ptr<GoalHandleRunMission> active_goal_handle_;
};

}  // namespace robosub_simulation
