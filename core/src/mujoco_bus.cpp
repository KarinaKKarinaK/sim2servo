#include "sim2servo/mujoco_bus.hpp"

#include <mujoco/mujoco.h>

#include <array>
#include <deque>
#include <stdexcept>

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
  double command_delay = 0.0;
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
    for (std::size_t j = 0; j < goal.size(); ++j) data->ctrl[actuator[j]] = goal[j];
  }

  void step_until(double t) {
    const double eps = 0.5 * model->opt.timestep;
    while (data->time < t - eps) {
      while (!pending.empty() && pending.front().due <= data->time + 1e-12) {
        apply(pending.front().goal);
        pending.pop_front();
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
  }
  for (const std::string& name : config.sensor_names()) {
    const int sensor = mj_name2id(m, mjOBJ_SENSOR, name.c_str());
    if (sensor < 0) throw std::runtime_error("MuJoCo model has no sensor '" + name + "'");
    if (m->sensor_dim[sensor] != 1)
      throw std::runtime_error("sensor '" + name + "' must be scalar");
    impl_->sensor_adr.push_back(m->sensor_adr[sensor]);
  }
  mj_forward(impl_->model, impl_->data);
}

MujocoBus::~MujocoBus() = default;

std::size_t MujocoBus::num_joints() const { return impl_->actuator.size(); }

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
