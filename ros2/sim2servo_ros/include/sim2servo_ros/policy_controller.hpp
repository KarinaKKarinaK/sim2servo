#pragma once

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "sim2servo/config.hpp"
#include "sim2servo/policy.hpp"

namespace sim2servo_ros {

// Runs an ONNX policy through sim2servo::PolicyController, the same observation and action
// mapping as `sim2servo run`. Parameters:
//   robot_config  robot YAML (absolute, or relative to this package's share directory)
//   policy        ONNX file (same rule)
//   update_rate   controller rate in Hz (standard ros2_control controller parameter)
// It claims the position command interface of every YAML joint and reads position, velocity and
// <name>/value for each "sensor:<name>" policy input.
class PolicyController : public controller_interface::ControllerInterface {
 public:
  PolicyController();
  ~PolicyController() override;
  PolicyController(const PolicyController&) = delete;
  PolicyController& operator=(const PolicyController&) = delete;
  PolicyController(PolicyController&&) = delete;
  PolicyController& operator=(PolicyController&&) = delete;

  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;

 private:
  std::vector<std::string> state_names() const;

  std::unique_ptr<sim2servo::RobotConfig> config_;
  std::unique_ptr<sim2servo::Policy> policy_;
  std::unique_ptr<sim2servo::PolicyController> core_;
  // Loaned interface index for each YAML joint and sensor.
  std::vector<std::size_t> command_index_, position_index_, velocity_index_, sensor_index_;
  sim2servo::Reading reading_;
  std::vector<double> goal_;
  std::optional<rclcpp::Time> t0_;
};

}  // namespace sim2servo_ros
