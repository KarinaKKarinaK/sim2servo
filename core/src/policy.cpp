#include "sim2servo/policy.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

namespace sim2servo {

PolicyController::PolicyController(const RobotConfig& config, Policy& policy)
    : config_(config), policy_(policy) {
  std::size_t sensor = 0;
  for (const auto& in : config.policy.inputs) {
    const auto colon = in.find(':');
    const std::string kind = in.substr(0, colon);
    const std::string name = in.substr(colon + 1);
    if (kind == "position") {
      inputs_.push_back({Source::kPosition, config.joint_index(name)});
    } else if (kind == "velocity") {
      inputs_.push_back({Source::kVelocity, config.joint_index(name)});
    } else if (kind == "action") {
      inputs_.push_back({Source::kAction, config.joint_index(name)});
    } else {
      inputs_.push_back({Source::kSensor, sensor++});
    }
  }
  for (const auto& out : config.policy.outputs) outputs_.push_back(config.joint_index(out));
  if (policy.input_size() != inputs_.size()) {
    throw std::invalid_argument("policy takes " + std::to_string(policy.input_size()) +
                                " inputs, the robot config lists " +
                                std::to_string(inputs_.size()));
  }
  if (policy.output_size() != outputs_.size()) {
    throw std::invalid_argument("policy gives " + std::to_string(policy.output_size()) +
                                " outputs, the robot config lists " +
                                std::to_string(outputs_.size()));
  }
  obs_.resize(inputs_.size());
  action_.resize(outputs_.size());
  last_goal_.resize(config.joints.size());
  for (std::size_t j = 0; j < config.joints.size(); ++j) last_goal_[j] = config.joints[j].home;
}

void PolicyController::update(double /*t*/, const Reading& reading, std::vector<double>& goal) {
  for (std::size_t i = 0; i < inputs_.size(); ++i) {
    const Input& in = inputs_[i];
    double value = 0.0;
    switch (in.source) {
      case Source::kPosition: value = reading.position[in.index]; break;
      case Source::kVelocity: value = reading.velocity[in.index]; break;
      case Source::kAction: value = last_goal_[in.index]; break;
      case Source::kSensor: value = reading.sensors.at(in.index); break;
    }
    obs_[i] = static_cast<float>(value);
  }
  policy_.act(obs_, action_);
  if (action_.size() != outputs_.size()) throw std::runtime_error("policy returned a wrong size");

  goal.resize(config_.joints.size());
  for (std::size_t j = 0; j < config_.joints.size(); ++j) goal[j] = config_.joints[j].home;
  for (std::size_t i = 0; i < outputs_.size(); ++i) {
    const JointConfig& joint = config_.joints[outputs_[i]];
    const double target =
        joint.home + config_.policy.action_scale * static_cast<double>(action_[i]);
    goal[outputs_[i]] = std::clamp(target, joint.min, joint.max);
  }
  last_goal_ = goal;
}

#ifndef SIM2SERVO_HAS_ONNX
std::unique_ptr<Policy> load_onnx_policy(const std::filesystem::path& /*path*/) {
  throw std::runtime_error("sim2servo was built without ONNX Runtime (SIM2SERVO_WITH_ONNX=OFF)");
}
#endif

}  // namespace sim2servo
