#pragma once

#include <cstddef>
#include <filesystem>
#include <memory>
#include <utility>
#include <vector>

#include "sim2servo/bus.hpp"
#include "sim2servo/config.hpp"

namespace sim2servo {

// Maps an observation to an action. float32, as exported by most training frameworks.
class Policy {
 public:
  Policy() = default;
  Policy(const Policy&) = delete;
  Policy& operator=(const Policy&) = delete;
  Policy(Policy&&) = delete;
  Policy& operator=(Policy&&) = delete;
  virtual ~Policy() = default;

  [[nodiscard]] virtual std::size_t input_size() const = 0;
  [[nodiscard]] virtual std::size_t output_size() const = 0;
  virtual void act(const std::vector<float>& obs, std::vector<float>& action) = 0;
};

// Returns the same action every step. Used for tests and for holding a pose.
class ConstantPolicy final : public Policy {
 public:
  ConstantPolicy(std::size_t input_size, std::vector<float> action)
      : input_size_(input_size), action_(std::move(action)) {}
  [[nodiscard]] std::size_t input_size() const override { return input_size_; }
  [[nodiscard]] std::size_t output_size() const override { return action_.size(); }
  void act(const std::vector<float>& /*obs*/, std::vector<float>& action) override {
    action = action_;
  }

 private:
  std::size_t input_size_;
  std::vector<float> action_;
};

// Loads an ONNX model with one float input [1, n] and one float output [1, m], run on one CPU
// thread. Throws std::runtime_error if sim2servo was built without ONNX Runtime.
std::unique_ptr<Policy> load_onnx_policy(const std::filesystem::path& path);

// Computes goals from readings. The loop calls update() once per tick.
class Controller {
 public:
  Controller() = default;
  Controller(const Controller&) = delete;
  Controller& operator=(const Controller&) = delete;
  Controller(Controller&&) = delete;
  Controller& operator=(Controller&&) = delete;
  virtual ~Controller() = default;

  virtual void update(double t, const Reading& reading, std::vector<double>& goal) = 0;
};

// Builds the observation from PolicyIo inputs, runs the policy, maps its action to joint goals.
// Joints that are not policy outputs hold their home position.
class PolicyController final : public Controller {
 public:
  PolicyController(const RobotConfig& config, Policy& policy);
  void update(double t, const Reading& reading, std::vector<double>& goal) override;

 private:
  enum class Source { kPosition, kVelocity, kAction, kSensor };
  struct Input {
    Source source;
    std::size_t index;
  };
  const RobotConfig& config_;
  Policy& policy_;
  std::vector<Input> inputs_;
  std::vector<std::size_t> outputs_;
  std::vector<float> obs_;
  std::vector<float> action_;
  std::vector<double> last_goal_;
};

// Needs no policy file and no inputs: moves every joint around home by a small multisine, so a
// logged run (`run --policy excite`) gives ActuatorID data without sensors. Each joint gets the
// sum of five sines from 0.25 to 2.6 Hz, each of amplitude config.excite.amplitude / 5, so the
// offset never exceeds that amplitude. Phases differ per joint. The amplitude fades in over the
// first second, so the run starts at home. Goals are clamped to the joint limits.
class ExciteController final : public Controller {
 public:
  explicit ExciteController(const RobotConfig& config) : config_(config) {}
  void update(double t, const Reading& reading, std::vector<double>& goal) override;

 private:
  const RobotConfig& config_;
};

}  // namespace sim2servo
