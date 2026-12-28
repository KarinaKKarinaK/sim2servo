#include "sim2servo/robot.hpp"

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <utility>

#include "sim2servo/realtime.hpp"

#ifdef SIM2SERVO_HAS_MUJOCO
#include "sim2servo/mujoco_bus.hpp"
#endif
#ifdef SIM2SERVO_HAS_FEETECH
#include "sim2servo/feetech_bus.hpp"
#endif
#ifdef SIM2SERVO_HAS_DYNAMIXEL
#include "sim2servo/dynamixel_bus.hpp"
#endif

namespace sim2servo {

namespace {

// Moves every joint from where it is to `target` in a straight line over `duration` seconds.
class MoveTo final : public Controller {
 public:
  MoveTo(std::vector<double> target, double duration)
      : target_(std::move(target)), duration_(duration) {}
  void update(double t, const Reading& reading, std::vector<double>& goal) override {
    if (start_.empty()) start_ = reading.position;
    const double a = std::min(1.0, t / duration_);
    for (std::size_t j = 0; j < goal.size(); ++j)
      goal[j] = start_[j] + a * (target_[j] - start_[j]);
  }
  [[nodiscard]] const std::vector<double>& start() const { return start_; }

 private:
  std::vector<double> target_;
  double duration_;
  std::vector<double> start_;
};

}  // namespace

namespace {

std::unique_ptr<Bus> open_bus(const RobotConfig& config, const std::string& port) {
  if (config.bus_type == "dynamixel") {
#ifdef SIM2SERVO_HAS_DYNAMIXEL
    auto bus = std::make_unique<DynamixelBus>(config, port);
    // The firmware shapes every goal with this profile; print it so it can go with the run log.
    for (const auto& profile : bus->profiles()) std::clog << describe(profile) << '\n';
    return bus;
#else
    (void)port;
    throw std::runtime_error("sim2servo was built without DynamixelBus (SIM2SERVO_WITH_DYNAMIXEL)");
#endif
  }
#ifdef SIM2SERVO_HAS_FEETECH
  return std::make_unique<FeetechBus>(config, port);
#else
  (void)port;
  throw std::runtime_error(
      "sim2servo was built without FeetechBus (Linux and macOS, SIM2SERVO_WITH_FEETECH)");
#endif
}

void maybe_setup_realtime(const RobotConfig& config) {
  if (!config.realtime) return;
  for (const auto& warning :
       setup_realtime({config.realtime_priority, config.realtime_cpu}).warnings) {
    std::cerr << "sim2servo: warning: " << warning << "; running without it\n";
  }
}

}  // namespace

Robot Robot::sim(RobotConfig config, double command_delay, bool realtime,
                 std::optional<FirmwareValues> firmware) {
#ifdef SIM2SERVO_HAS_MUJOCO
  if (config.sim_model.empty()) throw std::invalid_argument("robot config has no sim.model");
  Robot robot;
  robot.config_ = std::make_unique<RobotConfig>(std::move(config));
  MujocoBusOptions options;
  options.command_delay = command_delay;
  options.realtime = realtime || robot.config_->realtime;
  options.firmware = std::move(firmware);
  auto bus = std::make_unique<MujocoBus>(*robot.config_, options);
  robot.clock_ = &bus->clock();
  robot.bus_ = std::move(bus);
  return robot;
#else
  (void)config;
  (void)command_delay;
  (void)realtime;
  (void)firmware;
  throw std::runtime_error("sim2servo was built without MuJoCo (SIM2SERVO_WITH_MUJOCO=OFF)");
#endif
}

Robot Robot::hardware(RobotConfig config, const std::string& port) {
  Robot robot;
  robot.config_ = std::make_unique<RobotConfig>(std::move(config));
  robot.bus_ = open_bus(*robot.config_, port);
  robot.owned_clock_ = std::make_unique<SteadyClock>();
  robot.clock_ = robot.owned_clock_.get();
  return robot;
}

LoopResult Robot::run(Policy& policy, double rate_hz, double duration_s) {
  PolicyController controller(*config_, policy);
  return run(controller, rate_hz, duration_s);
}

void Robot::go_home() {
  if (!owned_clock_) return;  // simulation starts at home
  std::vector<double> home;
  for (const auto& j : config_->joints) home.push_back(j.home);
  MoveTo move(home, kHomeSeconds);
  run_loop(*bus_, *clock_, move, config_->joint_names(), {50.0, kHomeSeconds + 0.5});
  rest_ = move.start();
}

void Robot::go_back() {
  if (rest_.empty()) return;
  MoveTo move(rest_, kHomeSeconds);
  run_loop(*bus_, *clock_, move, config_->joint_names(), {50.0, kHomeSeconds + 0.5});
}

LoopResult Robot::run(Controller& controller, double rate_hz, double duration_s) {
  // Before go_home, so a bad value does not leave the arm holding at home.
  check_loop_options({rate_hz, duration_s});
  maybe_setup_realtime(*config_);
  go_home();
  LoopResult result =
      run_loop(*bus_, *clock_, controller, config_->joint_names(), {rate_hz, duration_s});
  go_back();
  return result;
}

ProbeResult Robot::probe(const ProbeOptions& options) {
  // Before go_home, so a bad value does not leave the arm holding at home.
  check_probe_options(options);
  maybe_setup_realtime(*config_);
  go_home();
  ProbeResult result = sim2servo::probe(*bus_, *clock_, *config_, options);
  go_back();
  return result;
}

bool has_mujoco() {
#ifdef SIM2SERVO_HAS_MUJOCO
  return true;
#else
  return false;
#endif
}

bool has_onnx() {
#ifdef SIM2SERVO_HAS_ONNX
  return true;
#else
  return false;
#endif
}

bool has_feetech() {
#ifdef SIM2SERVO_HAS_FEETECH
  return true;
#else
  return false;
#endif
}

bool has_dynamixel() {
#ifdef SIM2SERVO_HAS_DYNAMIXEL
  return true;
#else
  return false;
#endif
}

}  // namespace sim2servo
