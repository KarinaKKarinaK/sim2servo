#pragma once

#include <cstddef>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "sim2servo/bus.hpp"
#include "sim2servo/clock.hpp"
#include "sim2servo/config.hpp"
#include "sim2servo_ros/tick_logger.hpp"

namespace sim2servo_ros {

// ros2_control system on a sim2servo Bus. Hardware parameters (URDF <hardware><param>):
//   config      robot YAML (absolute, or relative to this package's share directory)   required
//   bus         mujoco | feetech | dynamixel                                            mujoco
//   port        serial port for feetech or dynamixel
//   log_csv     write every cycle to this CSV (sim2servo's run format) on deactivate    off
//   log_max_ticks  rows to reserve memory for; later cycles are not logged            100000
// Every joint of the YAML must be a URDF joint with a position command interface; position and
// velocity state interfaces are exported per joint. With MujocoBus each "sensor:<name>" policy
// input is also exported as state interface <name>/value, and read() steps the physics by the
// controller manager period.
class Sim2servoSystem : public hardware_interface::SystemInterface {
 public:
  Sim2servoSystem();
  ~Sim2servoSystem() override;
  Sim2servoSystem(const Sim2servoSystem&) = delete;
  Sim2servoSystem& operator=(const Sim2servoSystem&) = delete;
  Sim2servoSystem(Sim2servoSystem&&) = delete;
  Sim2servoSystem& operator=(Sim2servoSystem&&) = delete;

  CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams& params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;

 private:
  void save_log();

  sim2servo::RobotConfig config_;
  std::string bus_type_;
  std::string port_;
  std::filesystem::path log_path_;
  std::size_t log_max_ticks_ = 100000;

  std::unique_ptr<sim2servo::Bus> bus_;
  std::unique_ptr<sim2servo::Clock> steady_clock_;
  sim2servo::Clock* clock_ = nullptr;      // timestamps for the log
  sim2servo::Clock* sim_clock_ = nullptr;  // MujocoBus only: read() steps the physics with it

  std::vector<std::size_t> urdf_to_config_;  // URDF joint index -> YAML joint index
  std::vector<std::string> sensor_names_;
  std::vector<double> position_, velocity_, command_, sensors_;  // URDF joint order
  sim2servo::Reading reading_;                                   // YAML joint order
  std::vector<double> goal_;                                     // YAML joint order
  TickLogger logger_;
  bool log_pending_ = false;
};

}  // namespace sim2servo_ros
