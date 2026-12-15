#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <filesystem>
#include <stdexcept>

#include "sim2servo/config.hpp"

using Catch::Matchers::ContainsSubstring;

namespace {
const std::filesystem::path kRobots = std::filesystem::path(SIM2SERVO_SOURCE_DIR) / "robots";

const char* kMinimal = R"(
name: test
joints:
  - {name: a, id: 1}
  - {name: b, id: 2, sign: -1, min: -1.0, max: 1.0, home: 0.5}
)";
}  // namespace

TEST_CASE("so101.yaml loads") {
  const auto c = sim2servo::load_config(kRobots / "so101.yaml");
  CHECK(c.name == "so101");
  CHECK(c.rate_hz == 50.0);
  CHECK(c.baudrate == 1000000);
  REQUIRE(c.joints.size() == 6);
  CHECK(c.joints[3].name == "wrist_flex");
  CHECK(c.joints[3].id == 4);
  CHECK(c.joint_index("gripper") == 5);
  CHECK(c.policy.outputs == std::vector<std::string>{"wrist_flex"});
  CHECK(c.sensor_names() == std::vector<std::string>{"ball_pos", "ball_vel"});
  CHECK(c.sim_model.is_absolute());
  CHECK(std::filesystem::exists(c.sim_model));
}

TEST_CASE("open_duck_mini_v2.yaml loads") {
  const auto c = sim2servo::load_config(kRobots / "open_duck_mini_v2.yaml");
  CHECK(c.joints.size() == 14);
  CHECK(c.joints.front().id == 20);
  CHECK(c.joints[3].name == "left_knee");
  CHECK(c.joints[3].home == 1.368);
  CHECK(c.rate_hz == 50.0);
  // Downloaded by examples/open_duck/fetch.py, not part of the repo.
  CHECK(c.sim_model.filename() == "sim2servo_scene.xml");
}

TEST_CASE("koch_follower.yaml loads as a Dynamixel robot") {
  const auto c = sim2servo::load_config(kRobots / "koch_follower.yaml");
  CHECK(c.bus_type == "dynamixel");
  CHECK(c.baudrate == 1000000);
  REQUIRE(c.joints.size() == 6);
  CHECK(c.joints[5].name == "gripper");
  CHECK(c.joints[5].id == 6);
}

TEST_CASE("defaults and per-joint fields") {
  const auto c = sim2servo::parse_config(kMinimal);
  CHECK(c.bus_type == "feetech");
  CHECK(c.ticks_per_rev == 4096);
  CHECK(c.joints[0].offset == 2048);
  CHECK(c.joints[1].sign == -1);
  CHECK(c.joints[1].home == 0.5);
  CHECK_THROWS_AS(c.joint_index("missing"), std::invalid_argument);
  CHECK_FALSE(c.realtime);
  CHECK(c.realtime_priority == 80);
  CHECK(c.realtime_cpu == -1);
}

TEST_CASE("realtime keys") {
  const auto c = sim2servo::parse_config(
      "name: x\nrealtime: true\nrealtime_priority: 70\nrealtime_cpu: 3\n"
      "joints: [{name: a, id: 1}]");
  CHECK(c.realtime);
  CHECK(c.realtime_priority == 70);
  CHECK(c.realtime_cpu == 3);
}

TEST_CASE("invalid configs name the problem") {
  auto fails_with = [](const std::string& yaml, const std::string& text) {
    CHECK_THROWS_WITH(sim2servo::parse_config(yaml), ContainsSubstring(text));
  };
  fails_with("joints: [{name: a, id: 1}]", "missing 'name'");
  fails_with("name: x", "'joints' must be a non-empty list");
  fails_with("name: x\njoints: [{name: a, id: 1}, {name: b, id: 1}]", "duplicate servo id 1");
  fails_with("name: x\njoints: [{name: a, id: 1}, {name: a, id: 2}]", "duplicate joint name");
  fails_with("name: x\njoints: [{name: a, id: 1, sign: 2}]", "sign must be 1 or -1");
  fails_with("name: x\njoints: [{name: a, id: 1, min: 1, max: 0}]", "min must be below max");
  fails_with("name: x\njoints: [{name: a, id: one}]", "bad value for 'id'");
  fails_with("name: x\nrealtime: maybe\njoints: [{name: a, id: 1}]", "bad value for 'realtime'");
  fails_with("name: x\nrealtime_priority: 0\njoints: [{name: a, id: 1}]", "1 to 99");
  fails_with("name: x\njoints: [{name: a, id: 1}]\npolicy: {outputs: [b]}", "output 'b'");
  fails_with("name: x\njoints: [{name: a, id: 1}]\npolicy: {inputs: [torque:a]}", "input kind");
  fails_with("name: x\njoints: [{name: a, id: 1}]\npolicy: {inputs: [position:b]}",
             "unknown joint");
  fails_with("name: x\nbus: {type: can}\njoints: [{name: a, id: 1}]", "bus type must be");
  fails_with("name: [unclosed", "invalid YAML");
}
