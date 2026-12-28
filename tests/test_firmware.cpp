#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "alloc_counter.hpp"
#include "sim2servo/firmware.hpp"

#ifdef SIM2SERVO_HAS_MUJOCO
#include "sim2servo/config.hpp"
#include "sim2servo/mujoco_bus.hpp"
#endif

namespace fs = std::filesystem;

namespace {

const fs::path kData = fs::path(SIM2SERVO_SOURCE_DIR) / "tests/data";

std::vector<double> numbers(std::string text) {
  std::replace(text.begin(), text.end(), ',', ' ');
  std::replace(text.begin(), text.end(), '[', ' ');
  std::replace(text.begin(), text.end(), ']', ' ');
  std::istringstream in(text);
  std::vector<double> out;
  std::string word;
  while (in >> word) out.push_back(std::stod(word));  // stod reads "inf"
  return out;
}

// The values file ActuatorID's save_firmware writes ("key = value" lines, [registers], [[joint]]).
// The Python package reads these files with tomllib; this is only enough for the test fixtures.
sim2servo::FirmwareValues read_firmware(const fs::path& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path.string());
  std::map<std::string, std::vector<double>> registers;
  std::vector<std::map<std::string, std::string>> joints;
  std::string line;
  std::string section;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    if (line[0] == '[') {
      section = line;
      if (line == "[[joint]]") joints.emplace_back();
      continue;
    }
    const auto eq = line.find(" = ");
    if (eq == std::string::npos) continue;
    const std::string key = line.substr(0, eq);
    const std::string value = line.substr(eq + 3);
    if (section == "[registers]") registers[key] = numbers(value);
    if (section == "[[joint]]") joints.back()[key] = value;
  }
  sim2servo::FirmwareValues values;
  values.d_period = static_cast<int>(registers.at("d_period")[0]);
  values.counts = registers.at("counts")[0];
  for (std::size_t j = 0; j < joints.size(); ++j) {
    auto& joint = joints[j];
    auto reg = [&](const char* key) { return static_cast<int>(registers.at(key)[j]); };
    auto num = [&](const char* key) { return numbers(joint.at(key))[0]; };
    sim2servo::FirmwareJoint v;
    v.joint = joint.at("name").substr(1, joint.at("name").size() - 2);
    v.p = reg("P");
    v.d = reg("D");
    v.bias = reg("bias");
    v.dead_cw = reg("dead_cw");
    v.dead_ccw = reg("dead_ccw");
    v.torque_limit = reg("torque_limit");
    v.acceleration = registers.at("acceleration")[j];
    v.tau = num("tau");
    v.kemf = num("kemf");
    v.damping = num("damping");
    v.friction = num("friction");
    v.limit = num("limit");
    v.delay = num("delay");
    v.armature = num("armature");
    values.joints.push_back(v);
  }
  return values;
}

// Columns of a CSV with a header line, by name.
std::map<std::string, std::vector<double>> read_csv(const fs::path& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path.string());
  std::string line;
  std::getline(in, line);
  std::vector<std::string> names;
  std::istringstream header(line);
  for (std::string name; std::getline(header, name, ',');) names.push_back(name);
  std::map<std::string, std::vector<double>> columns;
  while (std::getline(in, line)) {
    const std::vector<double> row = numbers(line);
    for (std::size_t i = 0; i < names.size(); ++i) columns[names[i]].push_back(row.at(i));
  }
  return columns;
}

}  // namespace

// The fixtures come from ActuatorID's simulate_firmware (src/firmware.jl), sampled at 1 kHz:
// firmware_so101_duty.csv is the SO-101 arm with the follower's registers, a 10 ms delay and a
// step in every joint, with the drive of every tick; firmware_one_joint.csv is a single hinge.
TEST_CASE("FirmwareLoop gives simulate_firmware's drive tick for tick") {
  const auto values = read_firmware(kData / "firmware_so101.toml");
  REQUIRE(values.joints.size() == 6);
  CHECK(values.joints[5].torque_limit == 500);
  auto columns = read_csv(kData / "firmware_so101_duty.csv");
  const std::size_t ticks = columns.at("t").size();
  sim2servo::FirmwareLoop loop(values);
  std::vector<double> goal(6);
  std::vector<double> position(6);
  std::vector<double> velocity(6, 0.0);
  std::vector<double> torque(6);
  for (std::size_t j = 0; j < 6; ++j)
    position[j] = columns.at("angle_" + values.joints[j].joint)[0];
  loop.reset(position);
  int mismatches = 0;
  int driven = 0;
  std::size_t allocations = 0;
  for (std::size_t k = 0; k < ticks; ++k) {
    for (std::size_t j = 0; j < 6; ++j) {
      const std::string& name = values.joints[j].joint;
      goal[j] = columns.at("command_" + name)[k];
      position[j] = columns.at("angle_" + name)[k];
    }
    // Only the tick is counted: the column lookups above build strings, which allocate on
    // libstdc++.
    const auto ticking = sim2servo_test::allocation_count();
    loop.tick(goal.data(), position.data(), velocity.data(), torque.data());
    allocations += sim2servo_test::allocation_count() - ticking;
    for (std::size_t j = 0; j < 6; ++j) {
      const double expected = columns.at("duty_" + values.joints[j].joint)[k];
      // The drive is a whole number of 0.1 % steps (or a quarter or eighth of one): equal, not
      // near.
      if (std::abs(loop.duty()[j] - expected) > 1e-12) ++mismatches;
      if (expected != 0.0) ++driven;
      // velocity 0: the torque is tau * duty, clamped to the motor limit
      const auto& v = values.joints[j];
      CHECK(torque[j] == std::clamp(v.tau * loop.duty()[j], -v.limit, v.limit));
    }
  }
  CHECK(allocations == 0);
  CHECK(mismatches == 0);
  CHECK(driven > 1000);  // the fixture saturates, holds in the dead zone and moves in between
}

TEST_CASE("FirmwareLoop: dead zone, start-force bias, torque limit and back-EMF") {
  sim2servo::FirmwareJoint j;
  j.joint = "a";
  j.tau = 2.0;
  j.kemf = 0.5;
  j.limit = 1.5;
  sim2servo::FirmwareValues values;
  values.joints = {j};
  values.counts = 1.0;  // one count per radian, so the half counts below are exact
  const double count = 1.0;
  auto first_duty = [&](double offset_counts, double velocity, double* torque) {
    sim2servo::FirmwareLoop loop(values);
    loop.reset({0.0});
    const double goal = offset_counts * count;
    const double position = 0.0;
    loop.tick(&goal, &position, &velocity, torque);
    return loop.duty()[0];
  };
  double torque = 0.0;
  CHECK(first_duty(1.0, 0.0, &torque) == 0.0);                         // inside the dead zone
  CHECK(first_duty(3.0, 0.0, &torque) == (16.0 * 2 / 4 + 16) / 1000);  // 3 - 1 counts, plus bias
  CHECK(first_duty(-3.0, 0.0, &torque) == -(16.0 * 2 / 4 + 16) / 1000);
  CHECK(first_duty(2.5, 0.0, &torque) == (16.0 * 1 / 4 + 16) / 1000);  // 2.5 rounds to 2 counts
  CHECK(first_duty(600.0, 0.0, &torque) == 1.0);
  CHECK(torque == 1.5);  // 2 N m at full drive, clamped to the motor limit
  first_duty(600.0, 2.0, &torque);
  CHECK(torque == 2.0 - 0.5 * 2.0);  // back-EMF before the clamp
}

#ifdef SIM2SERVO_HAS_MUJOCO
TEST_CASE("MujocoBus with firmware values follows simulate_firmware on one joint") {
  const auto values = read_firmware(kData / "firmware_one_joint.toml");
  const auto columns = read_csv(kData / "firmware_one_joint.csv");
  const auto& command = columns.at("command_hinge");
  const auto& angle = columns.at("angle_hinge");
  auto config = sim2servo::parse_config(
      "name: one_joint\nsim:\n  model: firmware_one_joint.xml\n"
      "joints:\n  - {name: hinge, id: 1, min: -3, max: 3, home: 0.0}\n",
      kData);
  sim2servo::MujocoBusOptions options;
  options.firmware = values;
  sim2servo::MujocoBus bus(config, options);
  sim2servo::Reading r;
  double worst = 0.0;
  for (std::size_t k = 0; k + 1 < command.size(); ++k) {
    bus.write({command[k]});
    bus.clock().sleep_until(0.001 * static_cast<double>(k + 1));
    bus.read(r);
    worst = std::max(worst, std::abs(r.position[0] - angle[k + 1]));
  }
  // MuJoCo's Euler step with implicit joint damping is the semi-implicit step simulate_firmware
  // takes, so while the motor is not saturated (on this fixture the ramp keeps it below its limit)
  // the two agree to rounding, 3e-16 rad. A single count decided differently would show as 1.5
  // mrad, so the bound is far below a count. While saturated, MuJoCo would still integrate kemf
  // implicitly where simulate_firmware does not.
  CHECK(worst < 1e-9);
  CHECK(std::abs(r.position[0] - command.back()) < 3.0 / values.counts);  // it reached the goal

  options.firmware->joints[0].joint = "other";
  CHECK_THROWS(sim2servo::MujocoBus(config, options));
}

TEST_CASE("MujocoBus refuses firmware values on a timestep the loop cannot tick at") {
  auto config = sim2servo::parse_config(
      "name: so101\nsim:\n  model: ../../robots/models/so101_beam.xml\n"
      "joints:\n  - {name: wrist_flex, id: 4}\n",
      kData);
  sim2servo::MujocoBusOptions options;
  options.firmware = read_firmware(kData / "firmware_so101.toml");
  CHECK_THROWS_WITH(sim2servo::MujocoBus(config, options),
                    Catch::Matchers::ContainsSubstring("1 ms"));
}
#endif
