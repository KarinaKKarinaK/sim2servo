#include "sim2servo/mujoco_export.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <memory>
#include <stdexcept>

namespace sim2servo {
namespace {

struct SpecDeleter {
  void operator()(mjSpec* s) const { mj_deleteSpec(s); }
};

constexpr const char* kRangeName = "sim2servo_delay_range";

}  // namespace

void export_delay(const std::filesystem::path& model_in, const std::filesystem::path& model_out,
                  const DelayExport& spec) {
  if (spec.delay < 0.0 || spec.range_min < 0.0 || spec.range_min > spec.range_max) {
    throw std::invalid_argument("export_delay: need 0 <= range_min <= range_max and delay >= 0");
  }
  std::array<char, 1024> error{};
  std::unique_ptr<mjSpec, SpecDeleter> s(mj_parseXML(model_in.string().c_str(), nullptr,
                                                     error.data(), static_cast<int>(error.size())));
  if (!s) throw std::runtime_error("MuJoCo: " + std::string(error.data()));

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

  mjsElement* existing = mjs_findElement(s.get(), mjOBJ_NUMERIC, kRangeName);
  mjsNumeric* numeric = existing ? mjs_asNumeric(existing) : mjs_addNumeric(s.get());
  if (!existing) mjs_setName(numeric->element, kRangeName);
  const std::array<double, 2> range{spec.range_min, spec.range_max};
  mjs_setDouble(numeric->data, range.data(), 2);
  numeric->size = 2;

  mjModel* compiled = mj_compile(s.get(), nullptr);
  if (compiled == nullptr)
    throw std::runtime_error("MuJoCo: " + std::string(mjs_getError(s.get())));
  mj_deleteModel(compiled);
  if (mj_saveXML(s.get(), model_out.string().c_str(), error.data(),
                 static_cast<int>(error.size())) != 0) {
    throw std::runtime_error("MuJoCo: " + std::string(error.data()));
  }
}

}  // namespace sim2servo
