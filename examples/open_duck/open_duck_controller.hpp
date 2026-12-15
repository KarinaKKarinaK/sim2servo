#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "sim2servo/bus.hpp"
#include "sim2servo/config.hpp"
#include "sim2servo/policy.hpp"

namespace sim2servo::open_duck {

// Observation layout of the Open Duck Mini v2 walking policy (101 floats), as built by
// Open_Duck_Playground's mujoco_infer.py and Open_Duck_Mini_Runtime's v2_rl_walk_mujoco.py:
//   gyro(3), accelerometer(3), command(7), joint_pos - home(14), joint_vel * 0.05(14),
//   last 3 actions(3 x 14), motor targets(14), feet contacts(2), gait phase cos/sin(2).
// command is vx, vy, yaw rate, neck_pitch, head_pitch, head_yaw, head_roll.
// Action: target = home + 0.25 * action, rate-limited to max_motor_velocity.
struct Options {
  std::array<double, 7> command{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  double accelerometer_x_bias = 1.3;  // added to accel x, as in mujoco_infer.py
  double max_motor_velocity = 5.24;   // rad/s; <= 0 disables the limit
  int steps_in_period = 27;           // int(period 0.54 s * 50 fps), polynomial_coefficients.pkl
  double action_scale = 0.25;
  double velocity_scale = 0.05;
};

constexpr std::size_t kNumJoints = 14;
constexpr std::size_t kObsSize = 101;

// Sensor inputs the controller reads, in Reading::sensors order. Put these first in
// RobotConfig::policy.inputs; further sensors after them are ignored by the controller.
std::vector<std::string> sensor_inputs();

class Controller final : public sim2servo::Controller {
 public:
  // config must list the 14 joints in policy order (robots/open_duck_mini_v2.yaml).
  Controller(const RobotConfig& config, Policy& policy, Options options = {});
  void update(double t, const Reading& reading, std::vector<double>& goal) override;
  void set_command(const std::array<double, 7>& command) { options_.command = command; }
  [[nodiscard]] const std::vector<float>& last_obs() const { return obs_; }

 private:
  const RobotConfig& config_;
  Policy& policy_;
  Options options_;
  double rate_hz_;
  int phase_step_ = 0;
  std::vector<float> obs_;
  std::vector<float> action_;
  std::array<std::vector<double>, 3> past_actions_;  // newest first
  std::vector<double> targets_;
};

}  // namespace sim2servo::open_duck
