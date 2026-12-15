#include "sim2servo_ros/policy_controller.hpp"

#include <exception>
#include <stdexcept>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sim2servo_ros/paths.hpp"

namespace sim2servo_ros {

namespace {

template <typename Interfaces>
std::size_t find_interface(const Interfaces& interfaces, const std::string& name) {
  for (std::size_t i = 0; i < interfaces.size(); ++i)
    if (interfaces[i].get_name() == name) return i;
  throw std::runtime_error("interface '" + name + "' is not available");
}

}  // namespace

PolicyController::PolicyController() = default;
PolicyController::~PolicyController() = default;

controller_interface::CallbackReturn PolicyController::on_init() {
  try {
    auto_declare<std::string>("robot_config", "");
    auto_declare<std::string>("policy", "");
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PolicyController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  try {
    const std::string config = get_node()->get_parameter("robot_config").as_string();
    const std::string policy = get_node()->get_parameter("policy").as_string();
    if (config.empty()) throw std::runtime_error("parameter 'robot_config' is not set");
    if (policy.empty()) throw std::runtime_error("parameter 'policy' is not set");
    core_.reset();
    config_ =
        std::make_unique<sim2servo::RobotConfig>(sim2servo::load_config(resolve_path(config)));
    policy_ = sim2servo::load_onnx_policy(resolve_path(policy));
    core_ = std::make_unique<sim2servo::PolicyController>(*config_, *policy_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_node()->get_logger(), "policy for '%s': %zu inputs, %zu outputs",
              config_->name.c_str(), policy_->input_size(), policy_->output_size());
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PolicyController::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  core_.reset();
  policy_.reset();
  config_.reset();
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration PolicyController::command_interface_configuration()
    const {
  controller_interface::InterfaceConfiguration conf{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  if (config_)
    for (const auto& joint : config_->joint_names())
      conf.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
  return conf;
}

std::vector<std::string> PolicyController::state_names() const {
  std::vector<std::string> names;
  if (!config_) return names;
  for (const auto& joint : config_->joint_names()) {
    names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  for (const auto& sensor : config_->sensor_names()) names.push_back(sensor + "/value");
  return names;
}

controller_interface::InterfaceConfiguration PolicyController::state_interface_configuration()
    const {
  return {controller_interface::interface_configuration_type::INDIVIDUAL, state_names()};
}

controller_interface::CallbackReturn PolicyController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  try {
    command_index_.clear();
    position_index_.clear();
    velocity_index_.clear();
    sensor_index_.clear();
    for (const auto& joint : config_->joint_names()) {
      command_index_.push_back(
          find_interface(command_interfaces_, joint + "/" + hardware_interface::HW_IF_POSITION));
      position_index_.push_back(
          find_interface(state_interfaces_, joint + "/" + hardware_interface::HW_IF_POSITION));
      velocity_index_.push_back(
          find_interface(state_interfaces_, joint + "/" + hardware_interface::HW_IF_VELOCITY));
    }
    for (const auto& sensor : config_->sensor_names())
      sensor_index_.push_back(find_interface(state_interfaces_, sensor + "/value"));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  const std::size_t n = config_->joints.size();
  reading_.position.assign(n, 0.0);
  reading_.velocity.assign(n, 0.0);
  reading_.sensors.assign(sensor_index_.size(), 0.0);
  goal_.assign(n, 0.0);
  t0_.reset();
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type PolicyController::update(const rclcpp::Time& time,
                                                           const rclcpp::Duration& /*period*/) {
  if (!t0_) t0_ = time;
  // get_optional() is empty if the value could not be read this cycle; keep the last one then.
  const auto get = [this](std::size_t index, double& out) {
    if (const auto v = state_interfaces_[index].get_optional()) out = *v;
  };
  for (std::size_t j = 0; j < position_index_.size(); ++j) {
    get(position_index_[j], reading_.position[j]);
    get(velocity_index_[j], reading_.velocity[j]);
  }
  for (std::size_t s = 0; s < sensor_index_.size(); ++s) get(sensor_index_[s], reading_.sensors[s]);
  try {
    core_->update((time - *t0_).seconds(), reading_, goal_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, "%s", e.what());
    return controller_interface::return_type::ERROR;
  }
  for (std::size_t j = 0; j < command_index_.size(); ++j)
    (void)command_interfaces_[command_index_[j]].set_value(goal_[j]);
  return controller_interface::return_type::OK;
}

}  // namespace sim2servo_ros

PLUGINLIB_EXPORT_CLASS(sim2servo_ros::PolicyController, controller_interface::ControllerInterface)
