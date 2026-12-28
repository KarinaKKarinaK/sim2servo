#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>

#include "alloc_counter.hpp"
#include "sim2servo/log.hpp"
#include "sim2servo/mujoco_bus.hpp"
#include "sim2servo/mujoco_export.hpp"
#include "sim2servo/robot.hpp"

using Catch::Approx;
namespace fs = std::filesystem;

namespace {

const fs::path kRoot(SIM2SERVO_SOURCE_DIR);

sim2servo::RobotConfig so101() { return sim2servo::load_config(kRoot / "robots/so101.yaml"); }

double probe_delay(sim2servo::RobotConfig config, double injected) {
  auto robot = sim2servo::Robot::sim(std::move(config), injected);
  sim2servo::ProbeOptions options;
  options.joint = "wrist_flex";
  options.steps = 4;
  options.hold_s = 0.5;
  options.rate_hz = 250.0;  // 4 ms, a multiple of the 2 ms physics step
  const auto result = robot.probe(options);
  REQUIRE(result.delay.samples.size() == 4);
  CHECK(result.run.timing.overruns == 0);
  CHECK(result.run.timing.period_std == Approx(0.0).margin(1e-9));  // simulated clock
  return result.delay.mean;
}

}  // namespace

TEST_CASE("probe recovers a delay injected into the simulation") {
  const double base = probe_delay(so101(), 0.0);
  const double delayed = probe_delay(so101(), 0.040);
  CHECK(base < 0.015);  // actuator response only
  CHECK(delayed - base == Approx(0.040).margin(0.004));
}

TEST_CASE("export writes the delay into the MuJoCo model, and the sim then shows it") {
  const fs::path out = fs::temp_directory_path() / "sim2servo_test_export.xml";
  sim2servo::DelayExport spec;
  spec.delay = 0.030;
  spec.range_min = 0.020;
  spec.range_max = 0.045;
  sim2servo::export_delay(kRoot / "robots/models/so101_beam.xml", out, spec);

  std::array<char, 1024> error{};
  mjModel* m = mj_loadXML(out.string().c_str(), nullptr, error.data(), 1024);
  REQUIRE(m != nullptr);
  for (int i = 0; i < m->nu; ++i) {
    CHECK(m->actuator_delay[i] == Approx(0.030));
    CHECK(m->actuator_history[2 * i] == sim2servo::history_samples(0.045, m->opt.timestep));
  }
  const int range = mj_name2id(m, mjOBJ_NUMERIC, "sim2servo_delay_range");
  REQUIRE(range >= 0);
  CHECK(m->numeric_data[m->numeric_adr[range]] == Approx(0.020));
  CHECK(m->numeric_data[m->numeric_adr[range] + 1] == Approx(0.045));
  mj_deleteModel(m);

  // Probing the exported model measures the written delay on top of the actuator response.
  auto config = so101();
  const double base = probe_delay(config, 0.0);
  config.sim_model = out;
  CHECK(probe_delay(config, 0.0) - base == Approx(0.030).margin(0.004));
  fs::remove(out);
}

TEST_CASE("export_actuatorid writes fitted values with ActuatorID's mapping") {
  const fs::path out = fs::temp_directory_path() / "sim2servo_test_actuatorid.xml";
  sim2servo::ActuatorValues wrist;
  wrist.joint = "wrist_flex";
  wrist.kp = 21.8;
  wrist.kv = 0.9;
  wrist.damping = 0.33;
  wrist.friction = 0.25;
  wrist.limit = 1.3;
  wrist.delay = 0.0061;
  wrist.armature = 0.0164;
  wrist.acceleration = 39.0;
  sim2servo::ActuatorValues other = wrist;
  other.joint = "not_in_model";
  const auto done =
      sim2servo::export_actuatorid(kRoot / "robots/models/so101_beam.xml", out, {wrist, other});
  REQUIRE(done == std::vector<std::string>{"wrist_flex"});

  std::array<char, 1024> error{};
  mjModel* m = mj_loadXML(out.string().c_str(), nullptr, error.data(), 1024);
  REQUIRE(m != nullptr);
  const int a = mj_name2id(m, mjOBJ_ACTUATOR, "wrist_flex");
  const int dof = m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, "wrist_flex")];
  CHECK(m->actuator_gainprm[a * mjNGAIN] == Approx(21.8));
  CHECK(m->actuator_biasprm[a * mjNBIAS + 1] == Approx(-21.8));
  CHECK(m->actuator_biasprm[a * mjNBIAS + 2] == Approx(-0.9));
  CHECK(m->actuator_forcerange[2 * a] == Approx(-1.3));
  CHECK(m->actuator_forcerange[2 * a + 1] == Approx(1.3));
  CHECK(m->actuator_forcelimited[a] == 1);
  CHECK(m->actuator_delay[a] == Approx(0.0061));
  CHECK(m->actuator_history[2 * a] == 5);  // ceil(6.1 ms / 2 ms) + 1
  CHECK(m->dof_damping[dof] == Approx(0.33));
  CHECK(m->dof_frictionloss[dof] == Approx(0.25));
  CHECK(m->dof_armature[dof] == Approx(0.0164));
  const int acc = mj_name2id(m, mjOBJ_NUMERIC, "sim2servo_acceleration_wrist_flex");
  REQUIRE(acc >= 0);
  CHECK(m->numeric_data[m->numeric_adr[acc]] == Approx(39.0));
  // Joints without values keep the model's own.
  const int pan = mj_name2id(m, mjOBJ_ACTUATOR, "shoulder_pan");
  CHECK(m->actuator_gainprm[pan * mjNGAIN] == Approx(20.0));
  CHECK(m->actuator_delay[pan] == 0.0);
  mj_deleteModel(m);

  CHECK_THROWS_AS(
      sim2servo::export_actuatorid(kRoot / "robots/models/so101_beam.xml", out, {other}),
      std::runtime_error);
  fs::remove(out);
}

TEST_CASE("MujocoBus runs a model calibrated from ActuatorID values") {
  const fs::path dir = fs::temp_directory_path();
  sim2servo::ActuatorValues v;
  v.joint = "wrist_flex";
  v.kp = 21.8;
  v.kv = 0.9;
  v.damping = 0.33;
  v.friction = 0.25;
  v.limit = 1.3;
  v.delay = 0.020;
  v.armature = 0.0164;
  v.acceleration = 39.0;
  const fs::path model = kRoot / "robots/models/so101_beam.xml";
  sim2servo::export_actuatorid(model, dir / "sim2servo_test_ramped.xml", {v});
  v.acceleration = std::numeric_limits<double>::infinity();
  sim2servo::export_actuatorid(model, dir / "sim2servo_test_plain.xml", {v});

  struct Move {
    double held, early, late;  // held: largest distance from home while holding
  };
  auto step = [&](const fs::path& calibrated) {
    auto config = so101();
    config.sim_model = calibrated;
    std::size_t w = 0;
    while (config.joints[w].name != "wrist_flex") ++w;
    config.joints[w].home = 0.5;
    sim2servo::MujocoBus bus(config);
    sim2servo::Reading r;
    // Holding: the primed delay buffer keeps the joint at home from the first step.
    double worst = 0.0;
    for (int k = 1; k <= 50; ++k) {
      bus.clock().sleep_until(0.002 * k);
      bus.read(r);
      worst = std::max(worst, std::abs(r.position[w] - 0.5));
    }
    const double before = r.position[w];
    Move move{worst, 0.0, 0.0};
    std::vector<double> goal;
    for (const auto& j : config.joints) goal.push_back(j.home);
    goal[w] = 0.7;
    bus.write(goal);
    bus.clock().sleep_until(0.16);
    bus.read(r);
    move.early = r.position[w] - before;
    bus.clock().sleep_until(1.5);
    bus.read(r);
    move.late = r.position[w] - before;
    return move;
  };
  const Move ramped = step(dir / "sim2servo_test_ramped.xml");
  const Move plain = step(dir / "sim2servo_test_plain.xml");

  CHECK(ramped.held < 0.01);
  CHECK(plain.held < 0.01);
  // 60 ms after the step: 20 ms delay, then at most a 39 rad/s^2 ramp for 40 ms.
  CHECK(ramped.early < 0.5 * 39.0 * 0.04 * 0.04 + 0.005);
  CHECK(plain.early > ramped.early + 0.02);
  CHECK(ramped.late == Approx(0.2).margin(0.03));
  CHECK(plain.late == Approx(0.2).margin(0.03));
  fs::remove(dir / "sim2servo_test_ramped.xml");
  fs::remove(dir / "sim2servo_test_plain.xml");
}

TEST_CASE("MujocoBus ramps every joint at ActuatorID 0.16's fitted firmware limit") {
  // examples/so101_follower/follower.toml: ActuatorID 0.16 fit of an SO-101 follower, 2026-12-15.
  struct Fit {
    const char* joint;
    double kp, kv, damping, friction, limit, delay;
  };
  constexpr std::array<Fit, 6> kFits{{
      {"shoulder_pan", 28.74284103, 1.661650795, 0.07783923809, 0.1185166573, 0.7791094758,
       0.001852694153},
      {"shoulder_lift", 22.83310228, 0.4179775414, 0.3581182764, 3.782069492e-11, 1.805032074,
       0.007163040548},
      {"elbow_flex", 25.77757464, 0.686822845, 0.166924851, 0.09475622236, 1.649600363,
       0.004971323318},
      {"wrist_flex", 20.56412677, 1.041063625, 0.1703248896, 0.1642617429, 0.9709633853,
       1.66322376e-11},
      {"wrist_roll", 73.11329931, 4.008001988, 0.1294944029, 0.2161330076, 0.8106088393,
       0.00514183762},
      {"gripper", 77.96616147, 4.200575283, 0.2009421653, 0.2849353174, 0.9411725656,
       0.004845749974},
  }};
  constexpr double kAcceleration = 40.0;  // rad/s^2, the Feetech firmware ramp
  std::vector<sim2servo::ActuatorValues> values;
  for (const Fit& f : kFits) {
    sim2servo::ActuatorValues v;
    v.joint = f.joint;
    v.kp = f.kp;
    v.kv = f.kv;
    v.damping = f.damping;
    v.friction = f.friction;
    v.limit = f.limit;
    v.delay = f.delay;
    v.armature = 0.01596987992;
    v.acceleration = kAcceleration;
    values.push_back(v);
  }
  const fs::path dir = fs::temp_directory_path();
  const fs::path model = kRoot / "robots/models/so101_beam.xml";
  REQUIRE(sim2servo::export_actuatorid(model, dir / "sim2servo_test_016.xml", values).size() == 6);
  for (auto& v : values) v.acceleration = std::numeric_limits<double>::infinity();
  sim2servo::export_actuatorid(model, dir / "sim2servo_test_016_plain.xml", values);

  // A 0.1 rad step on every joint at t0. The ramped goal covers it in 2 sqrt(0.1 / 40) = 100 ms and
  // is halfway, 0.05 rad, after 50 ms; the joint, behind its goal, cannot be further than that.
  constexpr double kStep = 0.1;
  constexpr double kT0 = 0.1;
  auto moves = [&](const fs::path& calibrated) {
    auto config = so101();
    config.sim_model = calibrated;
    sim2servo::MujocoBus bus(config);
    sim2servo::Reading r;
    bus.clock().sleep_until(kT0);
    bus.read(r);
    const std::vector<double> before = r.position;
    std::vector<double> goal;
    for (const auto& j : config.joints) goal.push_back(j.home + kStep);
    bus.write(goal);
    std::vector<double> mid(6);
    std::vector<double> late(6);
    bus.clock().sleep_until(kT0 + 0.05);
    bus.read(r);
    for (std::size_t j = 0; j < 6; ++j) mid[j] = r.position[j] - before[j];
    bus.clock().sleep_until(kT0 + 1.5);
    bus.read(r);
    for (std::size_t j = 0; j < 6; ++j) late[j] = r.position[j] - before[j];
    return std::pair{mid, late};
  };
  const auto [ramped_mid, ramped_late] = moves(dir / "sim2servo_test_016.xml");
  const auto [plain_mid, plain_late] = moves(dir / "sim2servo_test_016_plain.xml");
  double ramped_sum = 0.0;
  double plain_sum = 0.0;
  for (std::size_t j = 0; j < 6; ++j) {
    INFO(kFits[j].joint << ": ramped " << ramped_mid[j] << ", plain " << plain_mid[j]);
    CHECK(ramped_mid[j] < 0.5 * kAcceleration * 0.05 * 0.05 + 0.002);
    CHECK(ramped_mid[j] <= plain_mid[j] + 1e-3);
    CHECK(ramped_late[j] == Approx(kStep).margin(0.02));
    CHECK(plain_late[j] == Approx(kStep).margin(0.02));
    ramped_sum += ramped_mid[j];
    plain_sum += plain_mid[j];
  }
  CHECK(plain_sum > ramped_sum + 0.1);
  fs::remove(dir / "sim2servo_test_016.xml");
  fs::remove(dir / "sim2servo_test_016_plain.xml");
}

TEST_CASE("MujocoBus rejects a config that does not match the model") {
  auto config = so101();
  config.joints[0].name = "no_such_joint";
  CHECK_THROWS(sim2servo::MujocoBus(config));
}

#ifdef SIM2SERVO_HAS_ONNX
namespace {

// Runs the policy and records the ball position (first sensor) every tick.
class Recorder final : public sim2servo::Controller {
 public:
  Recorder(const sim2servo::RobotConfig& config, sim2servo::Policy& policy)
      : inner_(config, policy) {}
  void update(double t, const sim2servo::Reading& r, std::vector<double>& goal) override {
    ball.push_back(r.sensors.at(0));
    inner_.update(t, r, goal);
  }
  std::vector<double> ball;

 private:
  sim2servo::PolicyController inner_;
};

}  // namespace

TEST_CASE("the trained beam policy balances the ball through the C++ loop") {
  const auto config = so101();
  auto policy = sim2servo::load_onnx_policy(kRoot / "examples/beam/beam.onnx");
  REQUIRE(policy->input_size() == 4);
  REQUIRE(policy->output_size() == 1);
  sim2servo::MujocoBus bus(config);
  Recorder recorder(config, *policy);
  const auto result =
      sim2servo::run_loop(bus, bus.clock(), recorder, config.joint_names(), {50.0, 10.0});

  REQUIRE(recorder.ball.size() == 500);
  CHECK(recorder.ball.front() == Approx(0.08));  // keyframe start
  double worst = 0.0;
  for (const double x : recorder.ball) worst = std::max(worst, std::abs(x));
  CHECK(worst < 0.13);                           // never reached the beam end
  CHECK(std::abs(recorder.ball.back()) < 0.02);  // settled near the center

  std::ostringstream csv;
  sim2servo::write_csv(result.log, csv);
  CHECK(csv.str().rfind("t,t_command,command_shoulder_pan,", 0) == 0);
}

TEST_CASE("ONNX policy reuses its tensors across ticks") {
  auto policy = sim2servo::load_onnx_policy(kRoot / "examples/beam/beam.onnx");
  const std::vector<float> obs{0.01f, 0.02f, 0.03f, 0.04f};
  std::vector<float> action;
  policy->act(obs, action);  // warm up: ONNX Runtime sets up its arena on the first run
  const std::vector<float> first = action;
  const float* data = action.data();
  // Allocations per act() over two windows. What is left is inside OrtRun (14 per call with ONNX
  // Runtime 1.23.2 on macOS, down from 20 when the tensors were made every tick); it must not grow.
  constexpr int kTicks = 500;
  std::size_t window[2] = {0, 0};
  for (std::size_t& w : window) {
    const std::size_t before = sim2servo_test::allocation_count();
    for (int i = 0; i < kTicks; ++i) policy->act(obs, action);
    w = sim2servo_test::allocation_count() - before;
  }
  UNSCOPED_INFO("operator new calls per act(): " << window[1] / kTicks);
  CHECK(action == first);
  CHECK(action.data() == data);
  CHECK(window[1] <= window[0]);
}

TEST_CASE("load_onnx_policy reports a missing file") {
  CHECK_THROWS_AS(sim2servo::load_onnx_policy("does_not_exist.onnx"), std::runtime_error);
}
#endif

TEST_CASE("a realtime MujocoBus keeps sim time in step with the wall clock") {
  sim2servo::RobotConfig config = so101();
  sim2servo::MujocoBusOptions options;
  options.realtime = true;
  sim2servo::MujocoBus bus(config, options);
  struct Hold final : sim2servo::Controller {
    void update(double /*t*/, const sim2servo::Reading& r, std::vector<double>& goal) override {
      goal.assign(r.position.size(), 0.0);
    }
  } hold;
  const auto result =
      sim2servo::run_loop(bus, bus.clock(), hold, config.joint_names(), {50.0, 0.4});
  // Shared CI runners can stall for tens of milliseconds, so only check that the loop was paced
  // by the wall clock (it neither ran ahead nor stopped), not how evenly.
  REQUIRE(result.timing.ticks >= 5);
  CHECK(result.timing.period_mean >= 0.015);
  CHECK(result.log.t_write.back() <= 0.6);
}

TEST_CASE("MujocoBus reads one component of a vector sensor with name[i]") {
  const fs::path xml = fs::temp_directory_path() / "sim2servo_test_vector_sensor.xml";
  {
    std::ofstream f(xml);
    f << R"(<mujoco><worldbody><body pos="0.1 0.2 0.3"><joint name="j" type="hinge"/>
      <geom size="0.01"/><site name="s" pos="0 0 0"/></body></worldbody>
      <actuator><position name="j" joint="j" kp="1"/></actuator>
      <sensor><framepos name="pos" objtype="site" objname="s"/></sensor></mujoco>)";
  }
  auto config = sim2servo::parse_config(
      "name: t\njoints: [{name: j, id: 1}]\n"
      "policy: {inputs: [\"sensor:pos[2]\", \"sensor:pos[0]\"], outputs: [j]}\n");
  config.sim_model = xml;
  {
    sim2servo::MujocoBus bus(config);
    sim2servo::Reading r;
    bus.read(r);
    REQUIRE(r.sensors.size() == 2);
    CHECK(r.sensors[0] == Approx(0.3));
    CHECK(r.sensors[1] == Approx(0.1));
  }
  config.policy.inputs = {"sensor:pos"};
  CHECK_THROWS_AS(sim2servo::MujocoBus(config), std::runtime_error);  // not scalar
  config.policy.inputs = {"sensor:pos[3]"};
  CHECK_THROWS_AS(sim2servo::MujocoBus(config), std::runtime_error);  // no such component
  fs::remove(xml);
}

TEST_CASE("probe rejects bad options before it moves the arm") {
  sim2servo::ProbeOptions options;
  options.hold_s = std::nan("");
  CHECK_THROWS_AS(sim2servo::check_probe_options(options), std::invalid_argument);
  options = {};
  options.rate_hz = 0.0;
  CHECK_THROWS_AS(sim2servo::check_probe_options(options), std::invalid_argument);
  CHECK_NOTHROW(sim2servo::check_probe_options(sim2servo::ProbeOptions{}));
}
