#include <catch2/catch_test_macros.hpp>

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
