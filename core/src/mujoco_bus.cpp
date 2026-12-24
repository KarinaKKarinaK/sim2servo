#include "sim2servo/mujoco_bus.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

#include "sim2servo/mujoco_export.hpp"

namespace sim2servo {

struct MujocoBus::Impl {
  // Simulated time. Sleeping steps the physics and applies delayed commands when they are due.
  class SimClock final : public Clock {
   public:
    explicit SimClock(Impl& impl) : impl_(impl) {}
    [[nodiscard]] double now() const override { return impl_.data->time; }
    void sleep_until(double t) override { impl_.step_until(t); }

   private:
    Impl& impl_;
  };

  // Wall time. sleep_until(t) steps the physics to the matching sim time, then sleeps until t, so
  // physics work happens in the time the loop would otherwise sleep.
  class RealtimeClock final : public Clock {
   public:
    explicit RealtimeClock(Impl& impl) : impl_(impl) {}
    [[nodiscard]] double now() const override { return wall_.now(); }
    void sleep_until(double t) override {
      if (!started_) {
        sim_minus_wall_ = impl_.data->time - t;
        started_ = true;
      }
      impl_.step_until(t + sim_minus_wall_);
      wall_.sleep_until(t);
    }

   private:
    Impl& impl_;
    SteadyClock wall_;
    double sim_minus_wall_ = 0.0;
    bool started_ = false;
  };

  struct Pending {
    double due;
    std::vector<double> goal;
  };

  mjModel* model = nullptr;
  mjData* data = nullptr;
  std::vector<int> qpos_adr;
  std::vector<int> dof_adr;
  std::vector<int> actuator;
  std::vector<int> sensor_adr;
  std::deque<Pending> pending;
  // Commands as written; ctrl is the command after the acceleration ramp, where a joint has one.
  std::vector<double> command;
  std::vector<double> acceleration;  // rad/s^2, inf: none
  std::vector<double> ramp_goal;
  std::vector<double> ramp_speed;
  double command_delay = 0.0;
  // ActuatorID's firmware model, when set: the loop runs every steps_per_tick physics steps.
  std::optional<FirmwareLoop> firmware;
  int steps_per_tick = 1;
  long steps = 0;
  std::vector<double> kemf;
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> torque;
  SimClock sim_clock{*this};
  RealtimeClock realtime_clock{*this};
  bool realtime = false;

  Impl() = default;
  Impl(const Impl&) = delete;
  Impl& operator=(const Impl&) = delete;
  Impl(Impl&&) = delete;
  Impl& operator=(Impl&&) = delete;
  ~Impl() {
    if (data != nullptr) mj_deleteData(data);
    if (model != nullptr) mj_deleteModel(model);
  }

  void apply(const std::vector<double>& goal) {
    command = goal;
    if (!firmware) update_ctrl(false);  // the firmware loop reads the command on its next tick
  }

  // The servo firmware's acceleration ramp, as ActuatorID's FirmwareRamp: the goal moves toward the
  // command as fast as it can while still able to stop on it, never accelerating faster than the
  // limit. Advanced by one physics step when `step` is set.
  void update_ctrl(bool step) {
    const double h = model->opt.timestep;
    for (std::size_t j = 0; j < command.size(); ++j) {
      const double a = acceleration[j];
      if (!std::isfinite(a)) {
        data->ctrl[actuator[j]] = command[j];
        continue;
      }
      if (step) {
        const double gap = command[j] - ramp_goal[j];
        const double wanted =
            std::copysign(std::min(std::sqrt(2.0 * a * std::abs(gap)), std::abs(gap) / h), gap);
        ramp_speed[j] += std::clamp(wanted - ramp_speed[j], -a * h, a * h);
        ramp_goal[j] += ramp_speed[j] * h;
      }
      data->ctrl[actuator[j]] = ramp_goal[j];
    }
  }

  // One firmware tick. The joint damping holds kemf, which MuJoCo integrates implicitly; adding
  // kemf * v back leaves the motor's own torque while it is not saturated.
  void firmware_tick() {
    for (std::size_t j = 0; j < actuator.size(); ++j) {
      position[j] = data->qpos[qpos_adr[j]];
      velocity[j] = data->qvel[dof_adr[j]];
    }
    firmware->tick(command.data(), position.data(), velocity.data(), torque.data());
    for (std::size_t j = 0; j < actuator.size(); ++j) {
      data->ctrl[actuator[j]] = torque[j] + kemf[j] * velocity[j];
    }
  }

  // Turns each joint's actuator into a torque motor for the firmware loop and puts the motor's
  // armature, damping and friction on the joint.
  void use_firmware(const RobotConfig& config, const FirmwareValues& values) {
    const double h = model->opt.timestep;
    steps_per_tick = static_cast<int>(std::lround(kFirmwareTick / h));
    if (steps_per_tick < 1 || std::abs(steps_per_tick * h - kFirmwareTick) > 1e-9) {
      throw std::runtime_error(
          "the firmware model ticks at 1 kHz: the MuJoCo timestep must be 1 ms "
          "or 1 ms divided by a whole number, not " +
          std::to_string(h) + " s");
    }
    FirmwareValues ordered;
    ordered.d_period = values.d_period;
    ordered.counts = values.counts;
    for (std::size_t j = 0; j < config.joints.size(); ++j) {
      const std::string& name = config.joints[j].name;
      const auto found = std::find_if(values.joints.begin(), values.joints.end(),
                                      [&](const FirmwareJoint& v) { return v.joint == name; });
      if (found == values.joints.end()) {
        throw std::runtime_error("the firmware values have no joint '" + name + "'");
      }
      ordered.joints.push_back(*found);
      const int dof = dof_adr[j];
      const int act = actuator[j];
      model->dof_armature[dof] = found->armature;
      model->dof_damping[dof] = found->damping + found->kemf;
      model->dof_frictionloss[dof] = found->friction;
      model->actuator_dyntype[act] = mjDYN_NONE;
      model->actuator_gaintype[act] = mjGAIN_FIXED;
      model->actuator_biastype[act] = mjBIAS_NONE;
      for (int k = 0; k < mjNGAIN; ++k) model->actuator_gainprm[act * mjNGAIN + k] = k == 0 ? 1 : 0;
      for (int k = 0; k < mjNBIAS; ++k) model->actuator_biasprm[act * mjNBIAS + k] = 0;
      for (int k = 0; k < 6; ++k) model->actuator_gear[act * 6 + k] = k == 0 ? 1 : 0;
      model->actuator_ctrllimited[act] = 0;
      model->actuator_forcelimited[act] = 0;
      model->actuator_delay[act] = 0;  // the firmware values carry their own delay
      kemf.push_back(found->kemf);
      data->ctrl[act] = 0.0;
    }
    firmware.emplace(std::move(ordered));
    position.assign(actuator.size(), 0.0);
    velocity.assign(actuator.size(), 0.0);
    torque.assign(actuator.size(), 0.0);
    for (std::size_t j = 0; j < actuator.size(); ++j) position[j] = data->qpos[qpos_adr[j]];
    firmware->reset(position);
  }

  void step_until(double t) {
    const double eps = 0.5 * model->opt.timestep;
    while (data->time < t - eps) {
      while (!pending.empty() && pending.front().due <= data->time + 1e-12) {
        apply(pending.front().goal);
        pending.pop_front();
      }
      if (firmware) {
        if (steps % steps_per_tick == 0) firmware_tick();
        ++steps;
      } else {
        update_ctrl(true);
      }
      mj_step(model, data);
    }
  }
};

MujocoBus::MujocoBus(const RobotConfig& config, MujocoBusOptions options)
    : impl_(std::make_unique<Impl>()) {
  std::array<char, 1024> error{};
  const std::string path = config.sim_model.string();
  impl_->model = mj_loadXML(path.c_str(), nullptr, error.data(), static_cast<int>(error.size()));
  if (impl_->model == nullptr) throw std::runtime_error("MuJoCo: " + path + ": " + error.data());
  impl_->data = mj_makeData(impl_->model);
  impl_->command_delay = options.command_delay;
  impl_->realtime = options.realtime;
  const mjModel* m = impl_->model;
  // Start from the keyframe "home" if there is one (sets non-actuated state, such as a ball).
  const int key = mj_name2id(m, mjOBJ_KEY, "home");
  if (key >= 0) mj_resetDataKeyframe(impl_->model, impl_->data, key);

  for (const JointConfig& j : config.joints) {
    const int joint = mj_name2id(m, mjOBJ_JOINT, j.name.c_str());
    const int act = mj_name2id(m, mjOBJ_ACTUATOR, j.name.c_str());
    if (joint < 0 || act < 0) {
      throw std::runtime_error("MuJoCo model needs a joint and an actuator named '" + j.name + "'");
    }
    if (m->jnt_type[joint] != mjJNT_HINGE && m->jnt_type[joint] != mjJNT_SLIDE) {
      throw std::runtime_error("joint '" + j.name + "' must be hinge or slide");
    }
    impl_->qpos_adr.push_back(m->jnt_qposadr[joint]);
    impl_->dof_adr.push_back(m->jnt_dofadr[joint]);
    impl_->actuator.push_back(act);
    impl_->data->qpos[m->jnt_qposadr[joint]] = j.home;
    impl_->data->ctrl[act] = j.home;
    impl_->command.push_back(j.home);
    impl_->ramp_goal.push_back(j.home);
    impl_->ramp_speed.push_back(0.0);
    // Acceleration limit from `sim2servo export` (MuJoCo has no field for it).
    const int numeric = mj_name2id(m, mjOBJ_NUMERIC, (kAccelerationPrefix + j.name).c_str());
    impl_->acceleration.push_back(numeric >= 0 && m->numeric_size[numeric] >= 1
                                      ? m->numeric_data[m->numeric_adr[numeric]]
                                      : std::numeric_limits<double>::infinity());
  }
  // Fill each delayed actuator's history with its starting command. Without this MuJoCo feeds
  // zeros until the first real command is old enough, and the arm drops toward zero for the
  // length of the delay (ActuatorID's sim.prime does the same).
  for (int i = 0; i < m->nu; ++i) {
    const int samples = m->actuator_history[2 * i];
    if (samples <= 0) continue;
    const std::vector<mjtNum> values(static_cast<std::size_t>(samples), impl_->data->ctrl[i]);
    mj_initCtrlHistory(m, impl_->data, i, nullptr, values.data());
  }
  // "name" reads a scalar sensor, "name[i]" component i of a vector sensor (gyro, accelerometer).
  for (const std::string& input : config.sensor_names()) {
    std::string name = input;
    int component = -1;
    const auto open = input.find('[');
    if (open != std::string::npos && input.back() == ']') {
      name = input.substr(0, open);
      const std::string index = input.substr(open + 1, input.size() - open - 2);
      if (index.empty() || index.find_first_not_of("0123456789") != std::string::npos)
        throw std::runtime_error("bad sensor component in '" + input + "'");
      component = std::stoi(index);
    }
    const int sensor = mj_name2id(m, mjOBJ_SENSOR, name.c_str());
    if (sensor < 0) throw std::runtime_error("MuJoCo model has no sensor '" + name + "'");
    if (component < 0 && m->sensor_dim[sensor] != 1)
      throw std::runtime_error("sensor '" + name + "' is not scalar; use '" + name + "[i]'");
    if (component >= m->sensor_dim[sensor])
      throw std::runtime_error("sensor '" + name + "' has no component " +
                               std::to_string(component));
    impl_->sensor_adr.push_back(m->sensor_adr[sensor] + std::max(component, 0));
  }
  if (options.firmware) impl_->use_firmware(config, *options.firmware);
  mj_forward(impl_->model, impl_->data);
}

MujocoBus::~MujocoBus() = default;

std::size_t MujocoBus::num_joints() const { return impl_->actuator.size(); }

std::size_t MujocoBus::num_sensors() const { return impl_->sensor_adr.size(); }

void MujocoBus::read(Reading& out) {
  const std::size_t n = impl_->actuator.size();
  out.position.resize(n);
  out.velocity.resize(n);
  for (std::size_t j = 0; j < n; ++j) {
    out.position[j] = impl_->data->qpos[impl_->qpos_adr[j]];
    out.velocity[j] = impl_->data->qvel[impl_->dof_adr[j]];
  }
  // Sensor values come from the last physics step, as in a plain MuJoCo training loop.
  out.sensors.resize(impl_->sensor_adr.size());
  for (std::size_t i = 0; i < impl_->sensor_adr.size(); ++i) {
    out.sensors[i] = impl_->data->sensordata[impl_->sensor_adr[i]];
  }
}

void MujocoBus::write(const std::vector<double>& goal) {
  if (goal.size() != impl_->actuator.size()) throw std::invalid_argument("goal size mismatch");
  if (impl_->command_delay > 0.0) {
    impl_->pending.push_back({impl_->data->time + impl_->command_delay, goal});
  } else {
    impl_->apply(goal);
  }
}

Clock& MujocoBus::clock() {
  if (impl_->realtime) return impl_->realtime_clock;
  return impl_->sim_clock;
}

}  // namespace sim2servo
