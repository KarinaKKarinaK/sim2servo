#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "sim2servo/policy.hpp"

namespace {
const char* kYaml = R"(
name: test
joints:
  - {name: a, id: 1, home: 0.2, min: -1.0, max: 1.0}
  - {name: b, id: 2, home: -0.1}
policy:
  inputs: [position:a, velocity:b, action:a]
  outputs: [a]
  action_scale: 0.5
)";
}  // namespace

TEST_CASE("PolicyController maps actions to goals around home, within limits") {
  const auto config = sim2servo::parse_config(kYaml);
  sim2servo::Reading reading{{0.0, 0.0}, {0.0, 0.0}, {}};
  std::vector<double> goal;

  sim2servo::ConstantPolicy small(3, {0.4F});
  sim2servo::PolicyController c1(config, small);
  c1.update(0.0, reading, goal);
  REQUIRE(goal.size() == 2);
  CHECK(goal[0] == 0.2 + 0.5 * static_cast<double>(0.4F));
  CHECK(goal[1] == -0.1);  // not a policy output: holds home

  sim2servo::ConstantPolicy large(3, {10.0F});
  sim2servo::PolicyController c2(config, large);
  c2.update(0.0, reading, goal);
  CHECK(goal[0] == 1.0);  // clamped to max
}

TEST_CASE("PolicyController checks the policy sizes against the config") {
  const auto config = sim2servo::parse_config(kYaml);
  sim2servo::ConstantPolicy wrong_inputs(2, {0.0F});
  CHECK_THROWS_AS(sim2servo::PolicyController(config, wrong_inputs), std::invalid_argument);
  sim2servo::ConstantPolicy wrong_outputs(3, {0.0F, 0.0F});
  CHECK_THROWS_AS(sim2servo::PolicyController(config, wrong_outputs), std::invalid_argument);
}

TEST_CASE("ExciteController moves every joint around home within the amplitude") {
  auto config = sim2servo::parse_config(std::string(kYaml) + "excite: {amplitude: 0.1}\n");
  config.joints[0].max = 0.25;  // home 0.2: the upper half of the motion is clamped
  sim2servo::ExciteController excite(config);
  const sim2servo::Reading reading{{0.0, 0.0}, {0.0, 0.0}, {}};
  std::vector<double> goal;

  excite.update(0.0, reading, goal);
  REQUIRE(goal.size() == 2);
  CHECK(goal[0] == 0.2);  // faded in: starts at home
  CHECK(goal[1] == -0.1);

  double peak_b = 0.0;
  double max_a = -1.0;
  bool joints_differ = false;
  for (int tick = 0; tick < 50 * 20; ++tick) {  // 20 s at 50 Hz
    excite.update(tick / 50.0, reading, goal);
    CHECK(std::abs(goal[1] + 0.1) <= 0.1 + 1e-12);
    CHECK(goal[0] <= 0.25);
    peak_b = std::max(peak_b, std::abs(goal[1] + 0.1));
    max_a = std::max(max_a, goal[0]);
    if (std::abs((goal[0] - 0.2) - (goal[1] + 0.1)) > 1e-3) joints_differ = true;
  }
  CHECK(peak_b > 0.05);  // uses a good part of the amplitude
  CHECK(max_a == 0.25);
  CHECK(joints_differ);
}

TEST_CASE("excite amplitude is checked") {
  CHECK(sim2servo::parse_config(kYaml).excite.amplitude == 0.05);
  CHECK_THROWS_AS(sim2servo::parse_config(std::string(kYaml) + "excite: {amplitude: 0}\n"),
                  std::runtime_error);
  CHECK_THROWS_AS(sim2servo::parse_config(std::string(kYaml) + "excite: {amplitude: 1.0}\n"),
                  std::runtime_error);
}
