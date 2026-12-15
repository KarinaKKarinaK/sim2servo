// Open Duck Mini v2 controller. The walk test needs the downloaded model and policy
// (examples/open_duck/fetch.py) and skips without them.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <filesystem>

#include "open_duck_controller.hpp"
#include "sim2servo/config.hpp"

using Catch::Approx;
namespace fs = std::filesystem;
namespace duck = sim2servo::open_duck;

namespace {

const fs::path kRoot(SIM2SERVO_SOURCE_DIR);

// Records the observation and returns a fixed action.
class FixedPolicy final : public sim2servo::Policy {
 public:
  explicit FixedPolicy(float value) : value_(value) {}
  [[nodiscard]] std::size_t input_size() const override { return duck::kObsSize; }
  [[nodiscard]] std::size_t output_size() const override { return duck::kNumJoints; }
  void act(const std::vector<float>& obs, std::vector<float>& action) override {
    seen = obs;
    action.assign(duck::kNumJoints, value_);
  }
  std::vector<float> seen;

 private:
  float value_;
};

sim2servo::Reading reading_at_home(const sim2servo::RobotConfig& c) {
  sim2servo::Reading r;
  for (const auto& j : c.joints) {
    r.position.push_back(j.home + 0.1);
    r.velocity.push_back(2.0);
  }
  r.sensors = {0.1, 0.2, 0.3, 0.0, 0.0, 9.81, 1.0, 0.0};  // gyro, accel, contacts
  return r;
}

}  // namespace

TEST_CASE("Open Duck observation follows the upstream 101-float layout") {
  const auto c = sim2servo::load_config(kRoot / "robots/open_duck_mini_v2.yaml");
  FixedPolicy policy(1.0F);
  duck::Options options;
  options.command = {0.15, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  duck::Controller controller(c, policy, options);
  std::vector<double> goal;
  const auto r = reading_at_home(c);
  controller.update(0.0, r, goal);

  const auto& o = policy.seen;
  REQUIRE(o.size() == 101);
  CHECK(o[0] == Approx(0.1));
  CHECK(o[3] == Approx(1.3));  // accelerometer x bias
  CHECK(o[5] == Approx(9.81));
  CHECK(o[6] == Approx(0.15));               // command vx
  CHECK(o[13] == Approx(0.1));               // first joint position minus home
  CHECK(o[27] == Approx(0.1));               // first joint velocity * 0.05
  CHECK(o[41] == 0.0F);                      // no past actions yet
  CHECK(o[83] == Approx(c.joints[0].home));  // motor targets start at home
  CHECK(o[97] == 1.0F);                      // left contact
  CHECK(o[98] == 0.0F);
  CHECK(o[99] == Approx(std::cos(2.0 * 3.14159265358979 / 27)));  // phase after one step

  // target = home + 0.25 * action, limited to 5.24 rad/s * 20 ms per tick.
  REQUIRE(goal.size() == 14);
  CHECK(goal[0] == Approx(std::min(c.joints[0].home + 0.1048, c.joints[0].max)));
  controller.update(0.02, r, goal);
  CHECK(policy.seen[41] == 1.0F);  // last action
  CHECK(policy.seen[55] == 0.0F);  // action before that
}

TEST_CASE("Open Duck controller rejects a policy of the wrong size") {
  const auto c = sim2servo::load_config(kRoot / "robots/open_duck_mini_v2.yaml");
  sim2servo::ConstantPolicy policy(10, std::vector<float>(14, 0.0F));
  CHECK_THROWS_AS(duck::Controller(c, policy), std::invalid_argument);
}

#ifdef SIM2SERVO_OPEN_DUCK_WALK
#include "sim2servo/robot.hpp"
#include "walk_check.hpp"

TEST_CASE("Open Duck walks forward in MuJoCo for 10 s without falling") {
  const auto c = sim2servo::load_config(kRoot / "robots/open_duck_mini_v2.yaml");
  const fs::path policy = kRoot / ".cache/open_duck/BEST_WALK_ONNX_2.onnx";
  if (!fs::exists(c.sim_model) || !fs::exists(policy) || !sim2servo::has_onnx())
    SKIP("run examples/open_duck/fetch.py to download the model and policy");
  duck::Options options;
  options.command[0] = 0.15;
  const auto r = duck::walk(c, policy, options, 10.0);
  CHECK(r.timing.ticks == 500);
  CHECK_FALSE(r.fell);
  CHECK(r.forward_m > 0.3);
}
#endif
