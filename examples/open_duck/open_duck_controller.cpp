#include "open_duck_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sim2servo::open_duck {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

std::vector<std::string> sensor_inputs() {
  return {"sensor:gyro[0]",           "sensor:gyro[1]",           "sensor:gyro[2]",
          "sensor:accelerometer[0]",  "sensor:accelerometer[1]",  "sensor:accelerometer[2]",
          "sensor:left_foot_contact", "sensor:right_foot_contact"};
}

Controller::Controller(const RobotConfig& config, Policy& policy, Options options)
    : config_(config), policy_(policy), options_(options), rate_hz_(config.rate_hz) {
  if (config.joints.size() != kNumJoints)
    throw std::invalid_argument("Open Duck needs 14 joints, config has " +
                                std::to_string(config.joints.size()));
  if (policy.input_size() != kObsSize || policy.output_size() != kNumJoints)
    throw std::invalid_argument("Open Duck policy must map 101 inputs to 14 outputs");
  if (options_.steps_in_period <= 0) throw std::invalid_argument("steps_in_period must be > 0");
  obs_.resize(kObsSize);
  action_.resize(kNumJoints);
  for (auto& a : past_actions_) a.assign(kNumJoints, 0.0);
  targets_.resize(kNumJoints);
  for (std::size_t j = 0; j < kNumJoints; ++j) targets_[j] = config.joints[j].home;
}

void Controller::update(double /*t*/, const Reading& reading, std::vector<double>& goal) {
  if (reading.sensors.size() < 8) throw std::runtime_error("Open Duck needs 8 sensor values");
  phase_step_ = (phase_step_ + 1) % options_.steps_in_period;
  const double phase = 2.0 * kPi * phase_step_ / options_.steps_in_period;

  std::size_t k = 0;
  auto put = [&](double v) { obs_[k++] = static_cast<float>(v); };
  for (std::size_t i = 0; i < 3; ++i) put(reading.sensors[i]);
  put(reading.sensors[3] + options_.accelerometer_x_bias);
  put(reading.sensors[4]);
  put(reading.sensors[5]);
  for (double c : options_.command) put(c);
  for (std::size_t j = 0; j < kNumJoints; ++j) put(reading.position[j] - config_.joints[j].home);
  for (std::size_t j = 0; j < kNumJoints; ++j) put(reading.velocity[j] * options_.velocity_scale);
  for (const auto& a : past_actions_)
    for (double v : a) put(v);
  for (double v : targets_) put(v);
  put(reading.sensors[6] > 0.0 ? 1.0 : 0.0);
  put(reading.sensors[7] > 0.0 ? 1.0 : 0.0);
  put(std::cos(phase));
  put(std::sin(phase));

  policy_.act(obs_, action_);
  if (action_.size() != kNumJoints) throw std::runtime_error("policy returned a wrong size");

  past_actions_[2].swap(past_actions_[1]);
  past_actions_[1].swap(past_actions_[0]);
  const double max_step = options_.max_motor_velocity / rate_hz_;
  goal.resize(kNumJoints);
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    const double a = static_cast<double>(action_[j]);
    past_actions_[0][j] = a;
    double target = config_.joints[j].home + options_.action_scale * a;
    if (options_.max_motor_velocity > 0.0)
      target = std::clamp(target, targets_[j] - max_step, targets_[j] + max_step);
    targets_[j] = target;
    goal[j] = std::clamp(target, config_.joints[j].min, config_.joints[j].max);
  }
}

}  // namespace sim2servo::open_duck
