#include "walk_check.hpp"

#include <algorithm>
#include <limits>

#include "sim2servo/mujoco_bus.hpp"

namespace sim2servo::open_duck {

namespace {

// Passes ticks to the duck controller and tracks the base pose from the extra sensors.
class Recorder final : public sim2servo::Controller {
 public:
  explicit Recorder(open_duck::Controller& inner) : inner_(inner) {}
  void update(double t, const Reading& r, std::vector<double>& goal) override {
    const double x = r.sensors.at(8), y = r.sensors.at(9), z = r.sensors.at(10);
    if (!started_) {
      x0_ = x;
      y0_ = y;
      started_ = true;
    }
    result.forward_m = x - x0_;
    result.sideways_m = y - y0_;
    result.min_height_m = std::min(result.min_height_m, z);
    result.min_up_z = std::min(result.min_up_z, r.sensors.at(11));
    inner_.update(t, r, goal);
  }
  WalkResult result{0.0, 0.0, std::numeric_limits<double>::infinity(),
                    std::numeric_limits<double>::infinity(), true, {}};

 private:
  open_duck::Controller& inner_;
  bool started_ = false;
  double x0_ = 0.0;
  double y0_ = 0.0;
};

}  // namespace

WalkResult walk(RobotConfig config, const std::filesystem::path& policy_path, const Options& options,
                double seconds) {
  config.policy.inputs = sensor_inputs();
  for (const char* s : {"sensor:position[0]", "sensor:position[1]", "sensor:position[2]",
                        "sensor:upvector[2]"})
    config.policy.inputs.emplace_back(s);
  MujocoBus bus(config);
  auto policy = load_onnx_policy(policy_path);
  open_duck::Controller duck(config, *policy, options);
  Recorder recorder(duck);
  LoopOptions loop;
  loop.rate_hz = config.rate_hz;
  loop.duration_s = seconds;
  const LoopResult run = run_loop(bus, bus.clock(), recorder, config.joint_names(), loop);
  WalkResult result = recorder.result;
  result.timing = run.timing;
  result.fell = result.min_height_m < 0.08 || result.min_up_z < 0.5;
  return result;
}

}  // namespace sim2servo::open_duck
