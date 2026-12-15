#include "sim2servo/robot.hpp"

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
      "sim2servo was built without FeetechBus (Linux only, SIM2SERVO_WITH_FEETECH)");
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

Robot Robot::sim(RobotConfig config, double command_delay, bool realtime) {
#ifdef SIM2SERVO_HAS_MUJOCO
  if (config.sim_model.empty()) throw std::invalid_argument("robot config has no sim.model");
  Robot robot;
  robot.config_ = std::make_unique<RobotConfig>(std::move(config));
  MujocoBusOptions options;
  options.command_delay = command_delay;
  options.realtime = realtime || robot.config_->realtime;
  auto bus = std::make_unique<MujocoBus>(*robot.config_, options);
  robot.clock_ = &bus->clock();
  robot.bus_ = std::move(bus);
  return robot;
#else
  (void)config;
  (void)command_delay;
  (void)realtime;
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

LoopResult Robot::run(Controller& controller, double rate_hz, double duration_s) {
  maybe_setup_realtime(*config_);
  return run_loop(*bus_, *clock_, controller, config_->joint_names(), {rate_hz, duration_s});
}

ProbeResult Robot::probe(const ProbeOptions& options) {
  maybe_setup_realtime(*config_);
  return sim2servo::probe(*bus_, *clock_, *config_, options);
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
