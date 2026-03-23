#include "robosub_control/thruster_manager.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include <stdexcept>

namespace robosub_control
{

ThrusterManager::ThrusterManager(const rclcpp::NodeOptions & options)
: Node("thruster_manager", options)
{
  // Declare parameters
  declare_parameter("vehicle_namespace", "bluerov2");
  declare_parameter("config_path", "");
  declare_parameter("scale_surge",  1.0);
  declare_parameter("scale_sway",   1.0);
  declare_parameter("scale_heave",  1.0);
  declare_parameter("scale_roll",   1.0);
  declare_parameter("scale_pitch",  1.0);
  declare_parameter("scale_yaw",    1.0);

  vehicle_namespace_ = get_parameter("vehicle_namespace").as_string();
  config_path_       = get_parameter("config_path").as_string();
  scale_surge_       = get_parameter("scale_surge").as_double();
  scale_sway_        = get_parameter("scale_sway").as_double();
  scale_heave_       = get_parameter("scale_heave").as_double();
  scale_roll_        = get_parameter("scale_roll").as_double();
  scale_pitch_       = get_parameter("scale_pitch").as_double();
  scale_yaw_         = get_parameter("scale_yaw").as_double();

  // Load thruster config
  if (config_path_.empty()) {
    try {
      auto pkg = ament_index_cpp::get_package_share_directory(vehicle_namespace_);
      config_path_ = pkg + "/config/thrusters.yaml";
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Could not find vehicle package '%s': %s",
        vehicle_namespace_.c_str(), e.what());
      throw;
    }
  }

  loadThrusterConfig(config_path_);
  computePseudoInverse();

  RCLCPP_INFO(get_logger(), "ThrusterManager: loaded %d thrusters from %s",
    n_thrusters_, config_path_.c_str());

  // Subscribers
  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", rclcpp::QoS(10),
    std::bind(&ThrusterManager::cmdVelCallback, this, std::placeholders::_1));

  // Publishers
  thruster_pub_ = create_publisher<robosub_interfaces::msg::ThrusterCommand>(
    "thruster_commands", rclcpp::QoS(10));
}

void ThrusterManager::loadThrusterConfig(const std::string & path)
{
  YAML::Node config;
  try {
    config = YAML::LoadFile(path);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "Failed to load thruster config: %s", e.what());
    throw;
  }

  auto thrusters_node = config["thrusters"];
  n_thrusters_ = thrusters_node["count"].as<int>();

  max_forces_.resize(n_thrusters_);
  min_forces_.resize(n_thrusters_);
  thruster_names_.resize(n_thrusters_);

  double max_f = thrusters_node["max_force_n"].as<double>();
  double min_f = thrusters_node["min_force_n"].as<double>();

  for (int i = 0; i < n_thrusters_; ++i) {
    max_forces_(i) = max_f;
    min_forces_(i) = min_f;
  }

  auto thruster_list = thrusters_node["list"];
  for (int i = 0; i < n_thrusters_; ++i) {
    thruster_names_[i] = thruster_list[i]["name"].as<std::string>();
  }

  // Load thrust allocation matrix (6 x n rows from YAML)
  auto tam_node = config["thrust_allocation_matrix"];
  tam_.resize(6, n_thrusters_);
  for (int row = 0; row < 6; ++row) {
    auto row_node = tam_node[row];
    for (int col = 0; col < n_thrusters_; ++col) {
      tam_(row, col) = row_node[col].as<double>();
    }
  }
}

void ThrusterManager::computePseudoInverse()
{
  // Moore-Penrose pseudo-inverse via SVD
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(
    tam_.transpose(), Eigen::ComputeFullU | Eigen::ComputeFullV);

  const double tolerance = 1e-9;
  Eigen::VectorXd inv_singular = svd.singularValues();
  for (int i = 0; i < inv_singular.size(); ++i) {
    inv_singular(i) = (std::abs(inv_singular(i)) > tolerance) ?
                      1.0 / inv_singular(i) : 0.0;
  }

  // TAM^+ = V * S^-1 * U^T  (dimensions: n_thrusters x 6)
  // But we want: forces = TAM^+ * wrench  (n_thrusters x 1)
  // TAM is 6 x n, TAM^+ is n x 6
  Eigen::MatrixXd tam_T = tam_.transpose();   // n x 6
  Eigen::JacobiSVD<Eigen::MatrixXd> svd2(tam_T, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::VectorXd sv = svd2.singularValues();
  Eigen::MatrixXd sv_inv = Eigen::MatrixXd::Zero(sv.size(), sv.size());
  for (int i = 0; i < sv.size(); ++i) {
    if (std::abs(sv(i)) > tolerance) {
      sv_inv(i, i) = 1.0 / sv(i);
    }
  }
  // TAM_pinv = V * sv_inv * U^T   -- this gives TAM^+ (n x 6) for tam (6 x n)
  // For TAM (6 x n): pinv = V * S^+ * U^T where SVD is of TAM
  Eigen::JacobiSVD<Eigen::MatrixXd> svd3(tam_, Eigen::ComputeFullU | Eigen::ComputeFullV);
  sv = svd3.singularValues();
  int rows = tam_.rows();
  int cols = tam_.cols();
  Eigen::MatrixXd sv_pinv = Eigen::MatrixXd::Zero(cols, rows);
  for (int i = 0; i < std::min((int)sv.size(), std::min(rows, cols)); ++i) {
    if (std::abs(sv(i)) > tolerance) {
      sv_pinv(i, i) = 1.0 / sv(i);
    }
  }
  tam_pinv_ = svd3.matrixV() * sv_pinv * svd3.matrixU().transpose();

  RCLCPP_DEBUG(get_logger(), "TAM pseudo-inverse computed: %ldx%ld",
    tam_pinv_.rows(), tam_pinv_.cols());
}

void ThrusterManager::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  // Build 6-DOF wrench vector from cmd_vel
  Eigen::VectorXd wrench(6);
  wrench(0) = msg->linear.x  * scale_surge_;
  wrench(1) = msg->linear.y  * scale_sway_;
  wrench(2) = msg->linear.z  * scale_heave_;
  wrench(3) = msg->angular.x * scale_roll_;
  wrench(4) = msg->angular.y * scale_pitch_;
  wrench(5) = msg->angular.z * scale_yaw_;

  // Allocate thrust
  Eigen::VectorXd forces = allocateThrust(wrench);
  forces = saturateForces(forces);

  // Publish
  robosub_interfaces::msg::ThrusterCommand cmd;
  cmd.header.stamp = now();
  cmd.valid = true;

  for (int i = 0; i < n_thrusters_; ++i) {
    cmd.forces.push_back(static_cast<float>(forces(i)));
    cmd.thruster_names.push_back(thruster_names_[i]);
  }

  thruster_pub_->publish(cmd);
}

Eigen::VectorXd ThrusterManager::allocateThrust(const Eigen::VectorXd & wrench)
{
  // forces = TAM_pinv * wrench
  return tam_pinv_ * wrench;
}

Eigen::VectorXd ThrusterManager::saturateForces(const Eigen::VectorXd & forces)
{
  Eigen::VectorXd saturated = forces;

  // Find the largest scaling needed to fit within limits
  double max_scale = 1.0;
  for (int i = 0; i < n_thrusters_; ++i) {
    if (forces(i) > max_forces_(i) && forces(i) > 0) {
      max_scale = std::max(max_scale, forces(i) / max_forces_(i));
    } else if (forces(i) < min_forces_(i) && forces(i) < 0) {
      max_scale = std::max(max_scale, forces(i) / min_forces_(i));
    }
  }

  // Scale down uniformly to preserve thrust direction
  if (max_scale > 1.0) {
    saturated /= max_scale;
  }

  // Hard clamp as final safety
  for (int i = 0; i < n_thrusters_; ++i) {
    saturated(i) = std::clamp(saturated(i), min_forces_(i), max_forces_(i));
  }

  return saturated;
}

}  // namespace robosub_control

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(robosub_control::ThrusterManager)
