#include "sim2servo/config.hpp"

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace sim2servo {
namespace {

[[noreturn]] void fail(const std::string& message) {
  throw std::runtime_error("robot config: " + message);
}

template <typename T>
T get(const YAML::Node& node, const std::string& key, const T& fallback) {
  const YAML::Node value = node[key];
  if (!value) return fallback;
  try {
    return value.as<T>();
  } catch (const YAML::Exception&) {
    fail("bad value for '" + key + "'");
  }
}

template <typename T>
T require(const YAML::Node& node, const std::string& key) {
  if (!node[key]) fail("missing '" + key + "'");
  return get<T>(node, key, T{});
}

}  // namespace

std::size_t RobotConfig::joint_index(const std::string& joint) const {
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (joints[i].name == joint) return i;
  }
  throw std::invalid_argument("no joint named '" + joint + "'");
}

std::vector<std::string> RobotConfig::joint_names() const {
  std::vector<std::string> names;
  names.reserve(joints.size());
  for (const auto& j : joints) names.push_back(j.name);
  return names;
}

std::vector<std::string> RobotConfig::sensor_names() const {
  std::vector<std::string> names;
  const std::string prefix = "sensor:";
  for (const auto& input : policy.inputs) {
    if (input.rfind(prefix, 0) == 0) names.push_back(input.substr(prefix.size()));
  }
  return names;
}

RobotConfig parse_config(const std::string& yaml, const std::filesystem::path& base_dir) {
  YAML::Node root;
  try {
    root = YAML::Load(yaml);
  } catch (const YAML::Exception& e) {
    fail(std::string("invalid YAML: ") + e.what());
  }
  if (!root.IsMap()) fail("top level must be a mapping");

  RobotConfig config;
  config.name = require<std::string>(root, "name");
  config.rate_hz = get<double>(root, "rate_hz", config.rate_hz);
  if (config.rate_hz <= 0.0) fail("'rate_hz' must be positive");
  config.realtime = get<bool>(root, "realtime", config.realtime);
  config.realtime_priority = get<int>(root, "realtime_priority", config.realtime_priority);
  if (config.realtime_priority < 1 || config.realtime_priority > 99)
    fail("'realtime_priority' must be 1 to 99");
  config.realtime_cpu = get<int>(root, "realtime_cpu", config.realtime_cpu);

  if (const YAML::Node bus = root["bus"]) {
    config.bus_type = get<std::string>(bus, "type", config.bus_type);
    if (config.bus_type != "feetech" && config.bus_type != "dynamixel")
      fail("bus type must be 'feetech' or 'dynamixel'");
    config.baudrate = get<int>(bus, "baudrate", config.baudrate);
    config.ticks_per_rev = get<int>(bus, "ticks_per_rev", config.ticks_per_rev);
  }
  if (const YAML::Node sim = root["sim"]) {
    const auto model = get<std::string>(sim, "model", "");
    if (!model.empty()) config.sim_model = base_dir / model;
  }

  const YAML::Node joints = root["joints"];
  if (!joints || !joints.IsSequence() || joints.size() == 0)
    fail("'joints' must be a non-empty list");
  for (const auto& node : joints) {
    JointConfig j;
    j.name = require<std::string>(node, "name");
    j.id = require<int>(node, "id");
    j.offset = get<int>(node, "offset", j.offset);
    j.sign = get<int>(node, "sign", j.sign);
    j.min = get<double>(node, "min", j.min);
    j.max = get<double>(node, "max", j.max);
    j.home = get<double>(node, "home", j.home);
    if (j.id < 0 || j.id > 253) fail("joint '" + j.name + "': id must be 0..253");
    if (j.sign != 1 && j.sign != -1) fail("joint '" + j.name + "': sign must be 1 or -1");
    if (j.min >= j.max) fail("joint '" + j.name + "': min must be below max");
    if (j.home < j.min || j.home > j.max) fail("joint '" + j.name + "': home outside limits");
    for (const auto& other : config.joints) {
      if (other.name == j.name) fail("duplicate joint name '" + j.name + "'");
      if (other.id == j.id) fail("duplicate servo id " + std::to_string(j.id));
    }
    config.joints.push_back(j);
  }

  if (const YAML::Node excite = root["excite"]) {
    config.excite.amplitude = get<double>(excite, "amplitude", config.excite.amplitude);
    if (!(config.excite.amplitude > 0.0 && config.excite.amplitude <= 0.5))
      fail("excite.amplitude must be above 0 and at most 0.5 rad");
  }

  if (const YAML::Node policy = root["policy"]) {
    config.policy.inputs = get<std::vector<std::string>>(policy, "inputs", {});
    config.policy.outputs = get<std::vector<std::string>>(policy, "outputs", {});
    config.policy.action_scale = get<double>(policy, "action_scale", 1.0);
    for (const auto& out : config.policy.outputs) {
      try {
        (void)config.joint_index(out);
      } catch (const std::invalid_argument&) {
        fail("policy output '" + out + "' is not a joint");
      }
    }
    for (const auto& in : config.policy.inputs) {
      const auto colon = in.find(':');
      const std::string kind = in.substr(0, colon);
      if (colon == std::string::npos || colon + 1 == in.size())
        fail("bad policy input '" + in + "'");
      if (kind == "position" || kind == "velocity" || kind == "action") {
        try {
          (void)config.joint_index(in.substr(colon + 1));
        } catch (const std::invalid_argument&) {
          fail("policy input '" + in + "' names an unknown joint");
        }
      } else if (kind != "sensor") {
        fail("bad policy input kind '" + kind + "'");
      }
    }
  }
  return config;
}

RobotConfig load_config(const std::filesystem::path& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open " + path.string());
  std::stringstream text;
  text << file.rdbuf();
  return parse_config(text.str(), std::filesystem::absolute(path).parent_path());
}

}  // namespace sim2servo
