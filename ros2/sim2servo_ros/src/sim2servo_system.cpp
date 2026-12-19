#include "sim2servo_ros/sim2servo_system.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sim2servo_ros/paths.hpp"

#ifdef SIM2SERVO_HAS_MUJOCO
#include "sim2servo/mujoco_bus.hpp"
#endif
#ifdef SIM2SERVO_HAS_FEETECH
#include "sim2servo/feetech_bus.hpp"
#endif
#ifdef SIM2SERVO_HAS_DYNAMIXEL
#include "sim2servo/dynamixel_bus.hpp"
#endif

namespace sim2servo_ros {

namespace {

rclcpp::Logger logger() { return rclcpp::get_logger("Sim2servoSystem"); }

std::string param(const hardware_interface::HardwareInfo& info, const std::string& key,
                  const std::string& fallback) {
  const auto it = info.hardware_parameters.find(key);
  return it == info.hardware_parameters.end() ? fallback : it->second;
}

}  // namespace

Sim2servoSystem::Sim2servoSystem() = default;

Sim2servoSystem::~Sim2servoSystem() {
  // The controller manager does not always deactivate hardware on shutdown.
  try {
    save_log();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger(), "%s", e.what());
  }
}

hardware_interface::CallbackReturn Sim2servoSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  try {
    const std::string config = param(info_, "config", "");
    if (config.empty())
      throw std::runtime_error("hardware parameter 'config' (robot YAML) is not set");
    config_ = sim2servo::load_config(resolve_path(config));
    bus_type_ = param(info_, "bus", "mujoco");
    port_ = param(info_, "port", "");
    log_path_ = param(info_, "log_csv", "");
    log_max_ticks_ = std::stoul(param(info_, "log_max_ticks", "100000"));
    if (bus_type_ != "mujoco" && bus_type_ != "feetech" && bus_type_ != "dynamixel")
      throw std::runtime_error("bus must be mujoco, feetech or dynamixel, not '" + bus_type_ + "'");
    if (bus_type_ != "mujoco" && port_.empty())
      throw std::runtime_error("bus '" + bus_type_ + "' needs the hardware parameter 'port'");

    if (info_.joints.size() != config_.joints.size())
      throw std::runtime_error("URDF has " + std::to_string(info_.joints.size()) +
                               " joints in <ros2_control>, the robot YAML " +
                               std::to_string(config_.joints.size()));
    urdf_to_config_.clear();
    for (const auto& joint : info_.joints) {
      urdf_to_config_.push_back(config_.joint_index(joint.name));  // throws if absent
      const bool has_position_command =
          std::any_of(joint.command_interfaces.begin(), joint.command_interfaces.end(),
                      [](const auto& c) { return c.name == hardware_interface::HW_IF_POSITION; });
      if (!has_position_command)
        throw std::runtime_error("joint '" + joint.name + "' needs a position command interface");
    }
    if (bus_type_ == "mujoco") sensor_names_ = config_.sensor_names();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  const std::size_t n = info_.joints.size();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  position_.assign(n, nan);
  velocity_.assign(n, nan);
  command_.assign(n, nan);
  sensors_.assign(sensor_names_.size(), nan);
  goal_.assign(n, 0.0);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Sim2servoSystem::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  try {
    if (bus_type_ == "mujoco") {
#ifdef SIM2SERVO_HAS_MUJOCO
      if (config_.sim_model.empty()) throw std::runtime_error("robot YAML has no sim.model");
      auto bus = std::make_unique<sim2servo::MujocoBus>(config_);
      sim_clock_ = &bus->clock();
      clock_ = sim_clock_;
      bus_ = std::move(bus);
#else
      throw std::runtime_error("sim2servo was built without MuJoCo");
#endif
    } else {
      if (bus_type_ == "feetech") {
#ifdef SIM2SERVO_HAS_FEETECH
        bus_ = std::make_unique<sim2servo::FeetechBus>(config_, port_);
#else
        throw std::runtime_error("sim2servo was built without FeetechBus (Linux and macOS)");
#endif
      } else {
#ifdef SIM2SERVO_HAS_DYNAMIXEL
        auto bus = std::make_unique<sim2servo::DynamixelBus>(config_, port_);
        for (const auto& profile : bus->profiles())
          RCLCPP_INFO(logger(), "%s", sim2servo::describe(profile).c_str());
        bus_ = std::move(bus);
#else
        throw std::runtime_error("sim2servo was built without DynamixelBus");
#endif
      }
      steady_clock_ = std::make_unique<sim2servo::SteadyClock>();
      clock_ = steady_clock_.get();
      sim_clock_ = nullptr;
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger(), "cannot open the %s bus: %s", bus_type_.c_str(), e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger(), "%s bus for '%s', %zu joints", bus_type_.c_str(), config_.name.c_str(),
              bus_->num_joints());
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Sim2servoSystem::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  bus_.reset();
  steady_clock_.reset();
  clock_ = sim_clock_ = nullptr;
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Sim2servoSystem::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!bus_) return CallbackReturn::ERROR;
  try {
    bus_->read(reading_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger(), "first read failed: %s", e.what());
    return CallbackReturn::ERROR;
  }
  // Hold the current pose until a controller writes.
  for (std::size_t i = 0; i < urdf_to_config_.size(); ++i) {
    position_[i] = reading_.position[urdf_to_config_[i]];
    velocity_[i] = reading_.velocity[urdf_to_config_[i]];
    command_[i] = position_[i];
  }
  for (std::size_t i = 0; i < sensors_.size(); ++i) sensors_[i] = reading_.sensors[i];
  if (!log_path_.empty()) {
    logger_.start(config_.joint_names(), log_max_ticks_);
    log_pending_ = true;
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Sim2servoSystem::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  try {
    save_log();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger(), "%s", e.what());
  }
  return CallbackReturn::SUCCESS;
}

void Sim2servoSystem::save_log() {
  if (!log_pending_) return;
  log_pending_ = false;
  logger_.write(log_path_);
  RCLCPP_INFO(logger(), "wrote %zu ticks to %s", logger_.size(), log_path_.c_str());
  if (logger_.dropped()) RCLCPP_WARN(logger(), "log was full; later ticks were dropped");
}

std::vector<hardware_interface::StateInterface> Sim2servoSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION,
                            &position_[i]);
    interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
                            &velocity_[i]);
  }
  for (std::size_t i = 0; i < sensor_names_.size(); ++i)
    interfaces.emplace_back(sensor_names_[i], "value", &sensors_[i]);
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> Sim2servoSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); ++i)
    interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &command_[i]);
  return interfaces;
}

hardware_interface::return_type Sim2servoSystem::read(const rclcpp::Time& /*time*/,
                                                      const rclcpp::Duration& period) {
  try {
    // MujocoBus: the physics advances by one controller manager period per cycle.
    if (sim_clock_ != nullptr) sim_clock_->sleep_until(sim_clock_->now() + period.seconds());
    const double t0 = clock_->now();
    bus_->read(reading_);
    const double t1 = clock_->now();
    for (std::size_t i = 0; i < urdf_to_config_.size(); ++i) {
      position_[i] = reading_.position[urdf_to_config_[i]];
      velocity_[i] = reading_.velocity[urdf_to_config_[i]];
    }
    for (std::size_t i = 0; i < sensors_.size(); ++i) sensors_[i] = reading_.sensors[i];
    if (log_pending_) logger_.begin_tick(0.5 * (t0 + t1), reading_.position);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger(), "read failed: %s", e.what());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Sim2servoSystem::write(const rclcpp::Time& /*time*/,
                                                       const rclcpp::Duration& /*period*/) {
  try {
    for (std::size_t i = 0; i < urdf_to_config_.size(); ++i) {
      const std::size_t j = urdf_to_config_[i];
      const auto& joint = config_.joints[j];
      // No command yet: hold the measured position. Every goal is clamped to the YAML limits.
      const double goal = std::isfinite(command_[i]) ? command_[i] : reading_.position[j];
      goal_[j] = std::clamp(goal, joint.min, joint.max);
    }
    bus_->write(goal_);
    if (log_pending_) logger_.end_tick(clock_->now(), goal_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger(), "write failed: %s", e.what());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace sim2servo_ros

PLUGINLIB_EXPORT_CLASS(sim2servo_ros::Sim2servoSystem, hardware_interface::SystemInterface)
