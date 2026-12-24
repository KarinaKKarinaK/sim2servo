#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <fstream>
#include <sstream>
#include <stdexcept>

#include "sim2servo/config.hpp"
#include "sim2servo/firmware.hpp"
#include "sim2servo/log.hpp"
#include "sim2servo/mujoco_export.hpp"
#include "sim2servo/robot.hpp"

namespace nb = nanobind;
using namespace nb::literals;

namespace {

nb::dict timing_dict(const sim2servo::TimingStats& t) {
  nb::dict d;
  d["ticks"] = t.ticks;
  d["overruns"] = t.overruns;
  d["period_mean"] = t.period_mean;
  d["period_std"] = t.period_std;
  d["period_min"] = t.period_min;
  d["period_max"] = t.period_max;
  d["read_mean"] = t.read_mean;
  d["read_max"] = t.read_max;
  d["compute_mean"] = t.compute_mean;
  d["compute_max"] = t.compute_max;
  d["write_mean"] = t.write_mean;
  d["write_max"] = t.write_max;
  return d;
}

void write_csv_file(const sim2servo::Log& log, const std::string& path) {
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot write " + path);
  sim2servo::write_csv(log, out);
}

}  // namespace

NB_MODULE(_core, m) {
  m.doc() = "C++ core of sim2servo";
  m.attr("has_mujoco") = sim2servo::has_mujoco();
  m.attr("has_onnx") = sim2servo::has_onnx();
  m.attr("has_feetech") = sim2servo::has_feetech();
  m.attr("has_dynamixel") = sim2servo::has_dynamixel();

  nb::class_<sim2servo::RobotConfig>(m, "RobotConfig")
      .def_ro("name", &sim2servo::RobotConfig::name)
      .def_ro("rate_hz", &sim2servo::RobotConfig::rate_hz)
      .def_rw("realtime", &sim2servo::RobotConfig::realtime)
      .def_prop_rw(
          "sim_model", [](const sim2servo::RobotConfig& c) { return c.sim_model.string(); },
          [](sim2servo::RobotConfig& c, const std::string& p) { c.sim_model = p; })
      .def_prop_ro("joint_names", &sim2servo::RobotConfig::joint_names);
  m.def(
      "load_config", [](const std::string& path) { return sim2servo::load_config(path); },
      "path"_a);

  nb::class_<sim2servo::LoopResult>(m, "RunResult")
      .def_prop_ro("timing", [](const sim2servo::LoopResult& r) { return timing_dict(r.timing); })
      .def_prop_ro("ticks", [](const sim2servo::LoopResult& r) { return r.log.size(); })
      .def_prop_ro("t_read", [](const sim2servo::LoopResult& r) { return r.log.t_read; })
      .def_prop_ro("position", [](const sim2servo::LoopResult& r) { return r.log.position; })
      .def_prop_ro("goal", [](const sim2servo::LoopResult& r) { return r.log.goal; })
      .def_prop_ro("sensors", [](const sim2servo::LoopResult& r) { return r.log.sensors; })
      .def(
          "write_csv",
          [](const sim2servo::LoopResult& r, const std::string& path) {
            write_csv_file(r.log, path);
          },
          "path"_a);

  nb::class_<sim2servo::ProbeResult>(m, "ProbeResult")
      .def_ro("joint", &sim2servo::ProbeResult::joint)
      .def_prop_ro("delay_mean", [](const sim2servo::ProbeResult& r) { return r.delay.mean; })
      .def_prop_ro("delay_std", [](const sim2servo::ProbeResult& r) { return r.delay.std; })
      .def_prop_ro("delay_min", [](const sim2servo::ProbeResult& r) { return r.delay.min; })
      .def_prop_ro("delay_max", [](const sim2servo::ProbeResult& r) { return r.delay.max; })
      .def_prop_ro("samples", [](const sim2servo::ProbeResult& r) { return r.delay.samples; })
      .def_ro("range_min", &sim2servo::ProbeResult::range_min)
      .def_ro("range_max", &sim2servo::ProbeResult::range_max)
      .def_prop_ro("timing",
                   [](const sim2servo::ProbeResult& r) { return timing_dict(r.run.timing); })
      .def("to_toml",
           [](const sim2servo::ProbeResult& r) {
             std::ostringstream out;
             sim2servo::write_probe_toml(r, out);
             return out.str();
           })
      .def(
          "write_csv",
          [](const sim2servo::ProbeResult& r, const std::string& path) {
            write_csv_file(r.run.log, path);
          },
          "path"_a);

  nb::class_<sim2servo::Robot>(m, "Robot")
      .def_static("sim", &sim2servo::Robot::sim, "config"_a, "command_delay"_a = 0.0,
                  "realtime"_a = false, "firmware"_a = nb::none())
      .def_static("hardware", &sim2servo::Robot::hardware, "config"_a, "port"_a)
      .def(
          "run",
          [](sim2servo::Robot& robot, const std::string& policy_path, double rate_hz,
             double duration_s) {
            if (policy_path == "excite") {
              sim2servo::ExciteController excite(robot.config());
              nb::gil_scoped_release release;
              return robot.run(excite, rate_hz, duration_s);
            }
            auto policy = sim2servo::load_onnx_policy(policy_path);
            nb::gil_scoped_release release;
            return robot.run(*policy, rate_hz, duration_s);
          },
          "policy"_a, "rate_hz"_a, "duration_s"_a)
      .def(
          "probe",
          [](sim2servo::Robot& robot, const std::string& joint, double amplitude, int steps,
             double hold_s, double rate_hz) {
            sim2servo::ProbeOptions options;
            options.joint = joint;
            options.amplitude = amplitude;
            options.steps = steps;
            options.hold_s = hold_s;
            options.rate_hz = rate_hz;
            nb::gil_scoped_release release;
            return robot.probe(options);
          },
          "joint"_a, "amplitude"_a, "steps"_a, "hold_s"_a, "rate_hz"_a);

  nb::class_<sim2servo::FirmwareJoint>(m, "FirmwareJoint")
      .def(nb::init<>())
      .def_rw("joint", &sim2servo::FirmwareJoint::joint)
      .def_rw("P", &sim2servo::FirmwareJoint::p)
      .def_rw("D", &sim2servo::FirmwareJoint::d)
      .def_rw("bias", &sim2servo::FirmwareJoint::bias)
      .def_rw("dead_cw", &sim2servo::FirmwareJoint::dead_cw)
      .def_rw("dead_ccw", &sim2servo::FirmwareJoint::dead_ccw)
      .def_rw("torque_limit", &sim2servo::FirmwareJoint::torque_limit)
      .def_rw("acceleration", &sim2servo::FirmwareJoint::acceleration)
      .def_rw("tau", &sim2servo::FirmwareJoint::tau)
      .def_rw("kemf", &sim2servo::FirmwareJoint::kemf)
      .def_rw("damping", &sim2servo::FirmwareJoint::damping)
      .def_rw("friction", &sim2servo::FirmwareJoint::friction)
      .def_rw("limit", &sim2servo::FirmwareJoint::limit)
      .def_rw("delay", &sim2servo::FirmwareJoint::delay)
      .def_rw("armature", &sim2servo::FirmwareJoint::armature);

  nb::class_<sim2servo::FirmwareValues>(m, "FirmwareValues")
      .def(nb::init<>())
      .def_rw("joints", &sim2servo::FirmwareValues::joints)
      .def_rw("d_period", &sim2servo::FirmwareValues::d_period)
      .def_rw("counts", &sim2servo::FirmwareValues::counts);

  nb::class_<sim2servo::ActuatorValues>(m, "ActuatorValues")
      .def(nb::init<>())
      .def_rw("joint", &sim2servo::ActuatorValues::joint)
      .def_rw("kp", &sim2servo::ActuatorValues::kp)
      .def_rw("kv", &sim2servo::ActuatorValues::kv)
      .def_rw("damping", &sim2servo::ActuatorValues::damping)
      .def_rw("friction", &sim2servo::ActuatorValues::friction)
      .def_rw("limit", &sim2servo::ActuatorValues::limit)
      .def_rw("delay", &sim2servo::ActuatorValues::delay)
      .def_rw("armature", &sim2servo::ActuatorValues::armature)
      .def_rw("acceleration", &sim2servo::ActuatorValues::acceleration);

  m.def(
      "export_delay",
      [](const std::string& model_in, const std::string& model_out, double delay, double range_min,
         double range_max) {
        sim2servo::DelayExport spec{delay, range_min, range_max, {}};
#ifdef SIM2SERVO_HAS_MUJOCO
        sim2servo::export_delay(model_in, model_out, spec);
#else
        (void)model_in;
        (void)model_out;
        (void)spec;
        throw std::runtime_error("sim2servo was built without MuJoCo");
#endif
      },
      "model_in"_a, "model_out"_a, "delay"_a, "range_min"_a, "range_max"_a);
  m.def(
      "export_actuatorid",
      [](const std::string& model_in, const std::string& model_out,
         const std::vector<sim2servo::ActuatorValues>& values) {
#ifdef SIM2SERVO_HAS_MUJOCO
        return sim2servo::export_actuatorid(model_in, model_out, values);
#else
        (void)model_in;
        (void)model_out;
        (void)values;
        throw std::runtime_error("sim2servo was built without MuJoCo");
#endif
      },
      "model_in"_a, "model_out"_a, "values"_a);
  m.def(
      "delay_snippet",
      [](double delay, double range_min, double range_max, double timestep) {
        return sim2servo::delay_snippet({delay, range_min, range_max, {}}, timestep);
      },
      "delay"_a, "range_min"_a, "range_max"_a, "timestep"_a = 0.002);
}
