#include "sim2servo/mujoco_export.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <memory>
#include <stdexcept>

namespace sim2servo {
namespace {

struct SpecDeleter {
  void operator()(mjSpec* s) const { mj_deleteSpec(s); }
};

constexpr const char* kRangeName = "sim2servo_delay_range";

using SpecPtr = std::unique_ptr<mjSpec, SpecDeleter>;

SpecPtr parse(const std::filesystem::path& model_in) {
  std::array<char, 1024> error{};
  SpecPtr s(mj_parseXML(model_in.string().c_str(), nullptr, error.data(),
                        static_cast<int>(error.size())));
  if (!s) throw std::runtime_error("MuJoCo: " + std::string(error.data()));
  return s;
}

void set_numeric(mjSpec* s, const std::string& name, const double* data, int size) {
  mjsElement* existing = mjs_findElement(s, mjOBJ_NUMERIC, name.c_str());
  mjsNumeric* numeric = existing ? mjs_asNumeric(existing) : mjs_addNumeric(s);
  if (!existing) mjs_setName(numeric->element, name.c_str());
  mjs_setDouble(numeric->data, data, size);
  numeric->size = size;
}

void compile_and_save(mjSpec* s, const std::filesystem::path& model_out) {
  mjModel* compiled = mj_compile(s, nullptr);
  if (compiled == nullptr) throw std::runtime_error("MuJoCo: " + std::string(mjs_getError(s)));
  mj_deleteModel(compiled);
  std::array<char, 1024> error{};
  if (mj_saveXML(s, model_out.string().c_str(), error.data(), static_cast<int>(error.size())) !=
      0) {
    throw std::runtime_error("MuJoCo: " + std::string(error.data()));
  }
}

}  // namespace

void export_delay(const std::filesystem::path& model_in, const std::filesystem::path& model_out,
                  const DelayExport& spec) {
  if (spec.delay < 0.0 || spec.range_min < 0.0 || spec.range_min > spec.range_max) {
    throw std::invalid_argument("export_delay: need 0 <= range_min <= range_max and delay >= 0");
  }
  SpecPtr s = parse(model_in);

  const int nsample = history_samples(std::max(spec.delay, spec.range_max), s->option.timestep);
  std::size_t changed = 0;
  for (mjsElement* el = mjs_firstElement(s.get(), mjOBJ_ACTUATOR); el != nullptr;
       el = mjs_nextElement(s.get(), el)) {
    const std::string name = mjs_getString(mjs_getName(el));
    if (!spec.actuators.empty() &&
        std::find(spec.actuators.begin(), spec.actuators.end(), name) == spec.actuators.end()) {
      continue;
    }
    mjsActuator* actuator = mjs_asActuator(el);
    actuator->delay = spec.delay;
    actuator->nsample = nsample;
    ++changed;
  }
  if (changed == 0 || (!spec.actuators.empty() && changed != spec.actuators.size())) {
    throw std::runtime_error("export_delay: actuators not found in " + model_in.string());
  }

  const std::array<double, 2> range{spec.range_min, spec.range_max};
  set_numeric(s.get(), kRangeName, range.data(), 2);
  compile_and_save(s.get(), model_out);
}

std::vector<std::string> export_actuatorid(const std::filesystem::path& model_in,
                                           const std::filesystem::path& model_out,
                                           const std::vector<ActuatorValues>& values) {
  SpecPtr s = parse(model_in);
  std::vector<std::string> done;
  for (mjsElement* el = mjs_firstElement(s.get(), mjOBJ_ACTUATOR); el != nullptr;
       el = mjs_nextElement(s.get(), el)) {
    mjsActuator* actuator = mjs_asActuator(el);
    const std::string target = mjs_getString(actuator->target);
    const auto v = std::find_if(values.begin(), values.end(),
                                [&](const ActuatorValues& x) { return x.joint == target; });
    if (v == values.end()) continue;
    mjsElement* joint_el = mjs_findElement(s.get(), mjOBJ_JOINT, target.c_str());
    if (joint_el == nullptr) continue;  // the actuator drives a tendon or site of that name
    mjsJoint* joint = mjs_asJoint(joint_el);
    joint->armature = v->armature;
    std::fill(std::begin(joint->damping), std::end(joint->damping), 0.0);
    joint->damping[0] = v->damping;
    joint->frictionloss = v->friction;
    actuator->gainprm[0] = v->kp;
    actuator->biasprm[1] = -v->kp;
    actuator->biasprm[2] = -v->kv;
    actuator->forcerange[0] = -v->limit;
    actuator->forcerange[1] = v->limit;
    actuator->forcelimited = mjLIMITED_TRUE;
    if (v->delay > 0.0) {
      actuator->delay = v->delay;
      actuator->nsample = static_cast<int>(std::ceil(v->delay / s->option.timestep - 1e-9)) + 1;
    }
    if (std::isfinite(v->acceleration)) {
      set_numeric(s.get(), kAccelerationPrefix + target, &v->acceleration, 1);
    }
    done.push_back(target);
  }
  if (done.empty()) {
    throw std::runtime_error("export_actuatorid: no actuator in " + model_in.string() +
                             " targets a joint in the values file");
  }
  compile_and_save(s.get(), model_out);
  return done;
}

}  // namespace sim2servo
