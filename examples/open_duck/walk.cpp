// Runs the Open Duck Mini v2 walking policy in MuJoCo through sim2servo's loop and checks that
// the duck walks forward without falling. Run examples/open_duck/fetch.py first.
//
//   open_duck_walk [--seconds 10] [--vx 0.15] [--policy PATH] [--config PATH]
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <string>

#include "sim2servo/robot.hpp"
#include "walk_check.hpp"

namespace fs = std::filesystem;

int main(int argc, char** argv) {
  const fs::path root(SIM2SERVO_SOURCE_DIR);
  fs::path config_path = root / "robots/open_duck_mini_v2.yaml";
  fs::path policy_path = root / ".cache/open_duck/BEST_WALK_ONNX_2.onnx";
  double seconds = 10.0;
  sim2servo::open_duck::Options options;
  options.command[0] = 0.15;  // m/s forward, the top of the trained command range
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string key = argv[i];
    const char* value = argv[i + 1];
    if (key == "--seconds") {
      seconds = std::stod(value);
    } else if (key == "--vx") {
      options.command[0] = std::stod(value);
    } else if (key == "--policy") {
      policy_path = value;
    } else if (key == "--config") {
      config_path = value;
    } else {
      std::fprintf(stderr, "unknown option %s\n", key.c_str());
      return 2;
    }
  }
  try {
    const auto config = sim2servo::load_config(config_path);
    if (!fs::exists(config.sim_model) || !fs::exists(policy_path)) {
      std::fprintf(stderr, "model or policy missing; run examples/open_duck/fetch.py first\n");
      return 2;
    }
    const auto r = sim2servo::open_duck::walk(config, policy_path, options, seconds);
    std::printf("ticks %zu, forward %.3f m, sideways %.3f m, min height %.3f m, min up_z %.3f\n",
                r.timing.ticks, r.forward_m, r.sideways_m, r.min_height_m, r.min_up_z);
    const bool ok = !r.fell && r.forward_m > 0.3;
    std::printf("%s\n", ok ? "PASS: walked forward without falling" : "FAIL");
    return ok ? 0 : 1;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 2;
  }
}
