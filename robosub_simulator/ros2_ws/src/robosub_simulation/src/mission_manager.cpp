#include "robosub_simulation/mission_manager.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <functional>
#include <thread>

namespace robosub_simulation
{

MissionManager::MissionManager(const rclcpp::NodeOptions & options)
: Node("mission_manager", options)
{
  // Parameters
  declare_parameter("default_mission_config", "");
  declare_parameter("status_publish_rate_hz",  5.0);
  declare_parameter("auto_start_mission",      false);

  // Publishers
  mission_state_pub_ = create_publisher<robosub_interfaces::msg::MissionState>(
    "/robosub/mission_state", rclcpp::QoS(10));

  score_pub_ = create_publisher<robosub_interfaces::msg::Score>(
    "/robosub/score", rclcpp::QoS(10));

  // Services
  set_mission_srv_ = create_service<robosub_interfaces::srv::SetMission>(
    "/robosub/set_mission",
    std::bind(&MissionManager::handleSetMission, this,
      std::placeholders::_1, std::placeholders::_2));

  spawn_task_srv_ = create_service<robosub_interfaces::srv::SpawnTask>(
    "/robosub/spawn_task",
    std::bind(&MissionManager::handleSpawnTask, this,
      std::placeholders::_1, std::placeholders::_2));

  // Action server
  run_mission_server_ = rclcpp_action::create_server<RunMissionAction>(
    this, "/robosub/run_mission",
    std::bind(&MissionManager::handleGoal,     this,
      std::placeholders::_1, std::placeholders::_2),
    std::bind(&MissionManager::handleCancel,   this, std::placeholders::_1),
    std::bind(&MissionManager::handleAccepted, this, std::placeholders::_1));

  // Status timer
  double rate = get_parameter("status_publish_rate_hz").as_double();
  auto period = std::chrono::duration<double>(1.0 / rate);
  status_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() {
      publishMissionState();
      publishScore();
    });

  // Auto-start if configured
  auto default_mission = get_parameter("default_mission_config").as_string();
  if (get_parameter("auto_start_mission").as_bool() && !default_mission.empty()) {
    RCLCPP_INFO(get_logger(), "Auto-loading mission: %s", default_mission.c_str());
    loadMissionFromYAML(default_mission);
  }

  RCLCPP_INFO(get_logger(), "MissionManager ready.");
}

bool MissionManager::loadMissionFromYAML(const std::string & yaml_path)
{
  YAML::Node config;
  try {
    config = YAML::LoadFile(yaml_path);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Failed to load mission YAML '%s': %s",
      yaml_path.c_str(), e.what());
    return false;
  }

  mission_name_ = config["mission"]["name"].as<std::string>("unnamed_mission");

  tasks_.clear();
  task_names_.clear();
  task_scores_.clear();
  completed_tasks_.clear();
  failed_tasks_.clear();
  current_task_index_ = -1;
  total_score_ = 0;
  max_score_   = 0;

  auto task_list = config["mission"]["tasks"];
  uint8_t task_id = 1;

  for (const auto & task_node : task_list) {
    std::string task_name = task_node["name"].as<std::string>();
    auto task = createTask(task_name, task_id++);

    if (!task) {
      RCLCPP_WARN(get_logger(), "Unknown task type: %s — skipping", task_name.c_str());
      continue;
    }

    configureTaskFromYAML(task, task_name, task_node);

    // Subscribe to this task's status topic
    auto sub = create_subscription<robosub_interfaces::msg::TaskStatus>(
      "/robosub/tasks/" + task_name + "/status", rclcpp::QoS(10),
      std::bind(&MissionManager::onTaskStatusUpdate, this, std::placeholders::_1));
    task_status_subs_.push_back(sub);

    tasks_.push_back(task);
    task_names_.push_back(task_name);
    task_scores_.push_back(0);
    max_score_ += task->score();
  }

  RCLCPP_INFO(get_logger(), "Mission '%s' loaded: %zu tasks",
    mission_name_.c_str(), tasks_.size());
  return true;
}

robosub_tasks::TaskBase::SharedPtr MissionManager::createTask(
  const std::string & task_name, uint8_t id)
{
  auto node_shared = shared_from_this();

  if (task_name == "gate") {
    return std::make_shared<robosub_tasks::GateTask>(node_shared, id);
  } else if (task_name == "slalom") {
    return std::make_shared<robosub_tasks::SlalomTask>(node_shared, id);
  } else if (task_name == "pinger") {
    return std::make_shared<robosub_tasks::PingerTask>(node_shared, id);
  } else if (task_name == "octagon") {
    return std::make_shared<robosub_tasks::OctagonTask>(node_shared, id);
  } else if (task_name == "waypoint") {
    return std::make_shared<robosub_tasks::WaypointTask>(node_shared, id);
  }
  return nullptr;
}

void MissionManager::configureTaskFromYAML(
  robosub_tasks::TaskBase::SharedPtr task,
  const std::string & task_name,
  const YAML::Node & node)
{
  if (task_name == "gate") {
    auto gate = std::dynamic_pointer_cast<robosub_tasks::GateTask>(task);
    gate->configure(
      node["position"]["x"].as<double>(0.0),
      node["position"]["y"].as<double>(0.0),
      node["position"]["z"].as<double>(-1.5),
      node["width"].as<double>(3.0),
      node["height"].as<double>(2.0),
      node["yaw_deg"].as<double>(0.0),
      node["time_bonus_threshold_sec"].as<double>(30.0));

  } else if (task_name == "slalom") {
    auto slalom = std::dynamic_pointer_cast<robosub_tasks::SlalomTask>(task);
    slalom->configure(
      node["start"]["x"].as<double>(5.0),
      node["start"]["y"].as<double>(0.0),
      node["depth"].as<double>(-1.5),
      node["num_poles"].as<int>(6),
      node["pole_spacing"].as<double>(2.5),
      node["pole_offset"].as<double>(1.5),
      node["time_bonus_threshold_sec"].as<double>(60.0));

  } else if (task_name == "pinger") {
    auto pinger = std::dynamic_pointer_cast<robosub_tasks::PingerTask>(task);
    pinger->configure(
      node["position"]["x"].as<double>(15.0),
      node["position"]["y"].as<double>(5.0),
      node["position"]["z"].as<double>(-2.0),
      node["frequency_hz"].as<double>(25000.0),
      node["localization_radius_m"].as<double>(2.0),
      node["hold_time_sec"].as<double>(5.0));

  } else if (task_name == "octagon") {
    auto octagon = std::dynamic_pointer_cast<robosub_tasks::OctagonTask>(task);
    octagon->configure(
      node["position"]["x"].as<double>(20.0),
      node["position"]["y"].as<double>(0.0),
      node["circumradius_m"].as<double>(2.5),
      node["surface_threshold_m"].as<double>(0.15));

  } else if (task_name == "waypoint") {
    auto waypoint_task = std::dynamic_pointer_cast<robosub_tasks::WaypointTask>(task);
    std::vector<robosub_tasks::WaypointTask::Waypoint> waypoints;

    if (node["waypoints"]) {
      for (const auto & wp_node : node["waypoints"]) {
        robosub_tasks::WaypointTask::Waypoint wp;
        wp.x            = wp_node["x"].as<double>(0.0);
        wp.y            = wp_node["y"].as<double>(0.0);
        wp.z            = wp_node["z"].as<double>(-1.5);
        wp.radius_m     = wp_node["radius_m"].as<double>(0.5);
        wp.hold_time_sec= wp_node["hold_time_sec"].as<double>(2.0);
        wp.label        = wp_node["label"].as<std::string>("");
        waypoints.push_back(wp);
      }
    }
    waypoint_task->configure(waypoints, node["time_limit_sec"].as<double>(120.0));
  }
}

void MissionManager::activateNextTask()
{
  current_task_index_++;

  if (current_task_index_ >= (int)tasks_.size()) {
    completeMission(true, "all_tasks_complete");
    return;
  }

  auto & task = tasks_[current_task_index_];
  RCLCPP_INFO(get_logger(), "Activating task %d/%zu: %s",
    current_task_index_ + 1, tasks_.size(), task->name().c_str());
  task->activate();
  publishMissionState();
}

void MissionManager::onTaskStatusUpdate(
  const robosub_interfaces::msg::TaskStatus::SharedPtr msg)
{
  latest_task_status_ = *msg;

  if (!mission_active_) return;
  if (current_task_index_ < 0 || current_task_index_ >= (int)tasks_.size()) return;

  auto & current_task = tasks_[current_task_index_];
  if (msg->task_name != current_task->name()) return;

  // Update score tracking
  task_scores_[current_task_index_] = msg->points_earned;
  total_score_ = 0;
  for (auto s : task_scores_) total_score_ += s;

  // React to task completion
  if (msg->state == robosub_interfaces::msg::TaskStatus::STATE_COMPLETED) {
    RCLCPP_INFO(get_logger(), "Task '%s' COMPLETED with %d points",
      msg->task_name.c_str(), msg->points_earned);
    completed_tasks_.push_back(msg->task_name);
    task_scores_[current_task_index_] = msg->points_earned;
    activateNextTask();

  } else if (msg->state == robosub_interfaces::msg::TaskStatus::STATE_FAILED ||
             msg->state == robosub_interfaces::msg::TaskStatus::STATE_TIMEOUT) {
    RCLCPP_WARN(get_logger(), "Task '%s' %s — advancing to next task",
      msg->task_name.c_str(),
      msg->state == robosub_interfaces::msg::TaskStatus::STATE_FAILED ? "FAILED" : "TIMED OUT");
    failed_tasks_.push_back(msg->task_name);
    activateNextTask();
  }
}

void MissionManager::completeMission(bool /*success*/, const std::string & reason)
{
  mission_active_ = false;
  RCLCPP_INFO(get_logger(), "Mission '%s' complete! Reason: %s  Final score: %d",
    mission_name_.c_str(), reason.c_str(), total_score_);
  publishMissionState();
  publishScore();
}

// ---- Service Handlers ----

void MissionManager::handleSetMission(
  const std::shared_ptr<robosub_interfaces::srv::SetMission::Request> req,
  std::shared_ptr<robosub_interfaces::srv::SetMission::Response> res)
{
  bool ok = loadMissionFromYAML(req->mission_config_path);
  res->success      = ok;
  res->message      = ok ? "Mission loaded" : "Failed to load mission";
  res->mission_name = mission_name_;
  res->task_count   = static_cast<uint8_t>(task_names_.size());
  res->task_names   = task_names_;
}

void MissionManager::handleSpawnTask(
  const std::shared_ptr<robosub_interfaces::srv::SpawnTask::Request> req,
  std::shared_ptr<robosub_interfaces::srv::SpawnTask::Response> res)
{
  auto task = createTask(req->task_name, static_cast<uint8_t>(tasks_.size() + 1));
  if (!task) {
    res->success = false;
    res->message = "Unknown task: " + req->task_name;
    return;
  }

  // Ad-hoc spawn — use default config or provided config
  YAML::Node empty_node;
  configureTaskFromYAML(task, req->task_name, empty_node);

  tasks_.push_back(task);
  task_names_.push_back(req->task_name);
  task_scores_.push_back(0);

  res->success = true;
  res->message = "Task '" + req->task_name + "' spawned";
  res->task_id = static_cast<uint32_t>(tasks_.size());
}

// ---- Action Server ----

rclcpp_action::GoalResponse MissionManager::handleGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const RunMissionAction::Goal> goal)
{
  if (mission_active_) {
    RCLCPP_WARN(get_logger(), "Mission already running — rejecting new goal");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (!goal->mission_config_path.empty()) {
    if (!loadMissionFromYAML(goal->mission_config_path)) {
      return rclcpp_action::GoalResponse::REJECT;
    }
  }

  if (tasks_.empty()) {
    RCLCPP_ERROR(get_logger(), "No tasks loaded — cannot start mission");
    return rclcpp_action::GoalResponse::REJECT;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MissionManager::handleCancel(
  const std::shared_ptr<GoalHandleRunMission>)
{
  RCLCPP_WARN(get_logger(), "Mission cancel requested");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MissionManager::handleAccepted(const std::shared_ptr<GoalHandleRunMission> handle)
{
  active_goal_handle_ = handle;
  std::thread([this, handle]() { executeMissionAction(handle); }).detach();
}

void MissionManager::executeMissionAction(
  const std::shared_ptr<GoalHandleRunMission> handle)
{
  mission_active_    = true;
  mission_start_time_ = now();
  current_task_index_ = -1;
  total_score_        = 0;

  RCLCPP_INFO(get_logger(), "Mission '%s' STARTED with %zu tasks",
    mission_name_.c_str(), tasks_.size());

  activateNextTask();

  // Spin waiting for mission to complete (task callbacks drive progression)
  rclcpp::Rate rate(10.0);
  auto goal = handle->get_goal();
  double time_limit = goal->time_limit_sec > 0
    ? goal->time_limit_sec
    : 1800.0;  // 30 min default

  while (rclcpp::ok() && mission_active_) {
    if (handle->is_canceling()) {
      completeMission(false, "aborted");
      break;
    }

    double elapsed = (now() - mission_start_time_).seconds();
    if (elapsed > time_limit) {
      RCLCPP_WARN(get_logger(), "Mission time limit (%.0fs) exceeded", time_limit);
      completeMission(false, "timeout");
      break;
    }

    // Publish feedback
    auto feedback = std::make_shared<RunMissionAction::Feedback>();
    feedback->elapsed_time_sec = static_cast<float>(elapsed);
    feedback->current_state.mission_name  = mission_name_;
    feedback->current_state.mission_state =
      robosub_interfaces::msg::MissionState::MISSION_RUNNING;
    feedback->current_state.current_task_index =
      static_cast<uint8_t>(std::max(0, current_task_index_));
    feedback->current_state.total_tasks = static_cast<uint8_t>(tasks_.size());
    feedback->current_score.total_score = total_score_;

    handle->publish_feedback(feedback);
    rate.sleep();
  }

  // Send result
  auto result = std::make_shared<RunMissionAction::Result>();
  result->final_score.total_score = total_score_;
  result->total_time_sec = static_cast<float>((now() - mission_start_time_).seconds());
  result->completed_tasks = completed_tasks_;
  result->completion_reason = mission_active_ ? "aborted" : "success";

  if (handle->is_canceling()) {
    handle->canceled(result);
  } else {
    handle->succeed(result);
  }

  RCLCPP_INFO(get_logger(), "Mission action complete. Score=%d, Time=%.1fs",
    total_score_, result->total_time_sec);
}

void MissionManager::updateScore()
{
  // Recompute total_score_ from per-task scores
  total_score_ = 0;
  for (auto s : task_scores_) {
    total_score_ += s;
  }
  // TODO: apply any global scoring modifiers (e.g. time bonuses) here
}

void MissionManager::publishMissionState()
{
  robosub_interfaces::msg::MissionState msg;
  msg.header.stamp = now();
  msg.mission_name = mission_name_;

  if (mission_active_) {
    msg.mission_state = robosub_interfaces::msg::MissionState::MISSION_RUNNING;
    msg.mission_time_sec = static_cast<float>((now() - mission_start_time_).seconds());
  } else if (!completed_tasks_.empty() || !failed_tasks_.empty()) {
    msg.mission_state = robosub_interfaces::msg::MissionState::MISSION_COMPLETE;
  } else {
    msg.mission_state = robosub_interfaces::msg::MissionState::MISSION_IDLE;
  }

  if (current_task_index_ >= 0 && current_task_index_ < (int)task_names_.size()) {
    msg.current_task_name  = task_names_[current_task_index_];
    msg.current_task_index = static_cast<uint8_t>(current_task_index_);
  }
  msg.total_tasks = static_cast<uint8_t>(tasks_.size());

  mission_state_pub_->publish(msg);
}

void MissionManager::publishScore()
{
  robosub_interfaces::msg::Score msg;
  msg.header.stamp        = now();
  msg.total_score         = total_score_;
  msg.max_possible_score  = max_score_;
  msg.completed_tasks     = completed_tasks_;
  msg.failed_tasks        = failed_tasks_;
  msg.task_scores         = task_scores_;
  msg.task_names          = task_names_;
  msg.mission_complete    = !mission_active_ && !completed_tasks_.empty();

  if (mission_active_) {
    msg.mission_elapsed_time_sec = static_cast<float>((now() - mission_start_time_).seconds());
  }

  score_pub_->publish(msg);
}

}  // namespace robosub_simulation

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(robosub_simulation::MissionManager)
