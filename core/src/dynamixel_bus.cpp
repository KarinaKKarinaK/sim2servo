// DynamixelBus on ROBOTIS' DynamixelSDK (Apache-2.0, https://github.com/ROBOTIS-GIT/DynamixelSDK).
// Register addresses from the X-series control table (e-manual, XL330/XL430/XM430).
// Not yet tested on hardware.
#include "sim2servo/dynamixel_bus.hpp"

#include <dynamixel_sdk.h>

#include <array>
#include <cstdio>
#include <iostream>
#include <stdexcept>

#include "sim2servo/serial_latency.hpp"
#include "sim2servo/units.hpp"

namespace sim2servo {

namespace {

constexpr double kProtocol = 2.0;
constexpr std::uint16_t kDriveMode = 10;             // 1 byte
constexpr std::uint16_t kOperatingMode = 11;         // 1 byte
constexpr std::uint16_t kTorqueEnable = 64;          // 1 byte
constexpr std::uint16_t kProfileAcceleration = 108;  // 4 bytes
constexpr std::uint16_t kProfileVelocity = 112;      // 4 bytes
constexpr std::uint16_t kGoalPosition = 116;         // 4 bytes
constexpr std::uint16_t kPresentVelocity = 128;      // 4 bytes, then Present Position (132)
constexpr std::uint16_t kReadBytes = 8;
constexpr std::uint16_t kGoalBytes = 4;

constexpr double kRpmPerUnit = 0.229;     // Present Velocity and Profile Velocity
constexpr double kRpm2PerUnit = 214.577;  // Profile Acceleration (velocity-based profile)

std::int32_t le32(const std::uint8_t* b) {
  return static_cast<std::int32_t>(
      static_cast<std::uint32_t>(b[0]) | (static_cast<std::uint32_t>(b[1]) << 8) |
      (static_cast<std::uint32_t>(b[2]) << 16) | (static_cast<std::uint32_t>(b[3]) << 24));
}

std::string servo(std::uint8_t id) { return "servo " + std::to_string(id); }

}  // namespace

double DynamixelProfile::acceleration_rad_s2() const {
  return acceleration * kRpm2PerUnit * 2.0 * kPi / 3600.0;
}

double DynamixelProfile::velocity_rad_s() const {
  return velocity * kRpmPerUnit * 2.0 * kPi / 60.0;
}

std::string describe(const DynamixelProfile& p) {
  char text[200];
  if (p.time_based()) {
    std::snprintf(
        text, sizeof text,
        "dynamixel id %d: operating mode %d, time-based profile, acceleration time %u ms, "
        "total time %u ms",
        p.id, p.operating_mode, p.acceleration, p.velocity);
  } else {
    std::snprintf(text, sizeof text,
                  "dynamixel id %d: operating mode %d, velocity-based profile, acceleration %u "
                  "(%.4g rad/s^2), velocity %u (%.4g rad/s), 0 is no limit",
                  p.id, p.operating_mode, p.acceleration, p.acceleration_rad_s2(), p.velocity,
                  p.velocity_rad_s());
  }
  return text;
}

struct DynamixelBus::Impl {
  const RobotConfig& config;
  std::unique_ptr<dynamixel::PortHandler> owned_port;  // set when the bus opened the port itself
  dynamixel::PortHandler* port = nullptr;
  dynamixel::PacketHandler* packet = dynamixel::PacketHandler::getPacketHandler(kProtocol);
  std::unique_ptr<dynamixel::GroupSyncRead> sync_read;
  std::unique_ptr<dynamixel::GroupSyncWrite> sync_write;
  std::vector<std::uint8_t> ids;
  std::vector<std::uint8_t> goal_bytes;  // kGoalBytes per joint, little endian
  std::vector<DynamixelProfile> profiles;
  std::array<std::uint8_t, kReadBytes> rx{};

  explicit Impl(const RobotConfig& c) : config(c) {}
  Impl(const Impl&) = delete;
  Impl& operator=(const Impl&) = delete;
  Impl(Impl&&) = delete;
  Impl& operator=(Impl&&) = delete;
  // Also runs when the constructor throws, so a failed ping still closes the port. Switches off
  // every motor it switched on, so the arm is never left holding a pose after the program ends.
  ~Impl() {
    std::uint8_t error = 0;
    for (const auto& p : profiles) {
      packet->write1ByteTxRx(port, static_cast<std::uint8_t>(p.id), kTorqueEnable, 0, &error);
    }
    if (owned_port) owned_port->closePort();
  }

  // Throws if a transfer failed or the servo reported an error. Call the transfer first and pass
  // its result: in check(transfer(&error), error, ...) the order of evaluation is unspecified, and
  // GCC on x86-64 copies `error` before the transfer sets it.
  void check(int result, std::uint8_t error, std::uint8_t id, const char* what) const {
    if (result != COMM_SUCCESS) {
      throw std::runtime_error(std::string(what) + " failed for " + servo(id) + ": " +
                               packet->getTxRxResult(result));
    }
    if (error != 0) {
      throw std::runtime_error(servo(id) + " reports " + packet->getRxPacketError(error));
    }
  }

  std::uint8_t read1(std::uint8_t id, std::uint16_t address) {
    std::uint8_t value = 0;
    std::uint8_t error = 0;
    const int result = packet->read1ByteTxRx(port, id, address, &value, &error);
    check(result, error, id, "read");
    return value;
  }

  std::uint32_t read4(std::uint8_t id, std::uint16_t address) {
    std::uint32_t value = 0;
    std::uint8_t error = 0;
    const int result = packet->read4ByteTxRx(port, id, address, &value, &error);
    check(result, error, id, "read");
    return value;
  }

  void connect() {
    for (const auto& j : config.joints) ids.push_back(static_cast<std::uint8_t>(j.id));
    goal_bytes.assign(ids.size() * kGoalBytes, 0);
    sync_read =
        std::make_unique<dynamixel::GroupSyncRead>(port, packet, kPresentVelocity, kReadBytes);
    sync_write =
        std::make_unique<dynamixel::GroupSyncWrite>(port, packet, kGoalPosition, kGoalBytes);
    for (std::size_t i = 0; i < ids.size(); ++i) {
      const std::uint8_t id = ids[i];
      std::uint16_t model = 0;
      std::uint8_t error = 0;
      if (packet->ping(port, id, &model, &error) != COMM_SUCCESS) {
        throw std::runtime_error(servo(id) + " did not answer");
      }
      DynamixelProfile p;
      p.id = id;
      p.operating_mode = read1(id, kOperatingMode);
      if (p.operating_mode < 3 || p.operating_mode > 5) {
        throw std::runtime_error(servo(id) + ": operating mode " +
                                 std::to_string(p.operating_mode) +
                                 " is not a position mode (3, 4 or 5)");
      }
      p.drive_mode = read1(id, kDriveMode);
      p.acceleration = read4(id, kProfileAcceleration);
      p.velocity = read4(id, kProfileVelocity);
      profiles.push_back(p);
      const int result = packet->write1ByteTxRx(port, id, kTorqueEnable, 1, &error);
      check(result, error, id, "torque enable");
      sync_read->addParam(id);
      sync_write->addParam(id, &goal_bytes[i * kGoalBytes]);
    }
  }
};

DynamixelBus::DynamixelBus(const RobotConfig& config, const std::string& port)
    : impl_(std::make_unique<Impl>(config)) {
  impl_->owned_port.reset(dynamixel::PortHandler::getPortHandler(port.c_str()));
  impl_->port = impl_->owned_port.get();
  if (!impl_->port->openPort()) {
    impl_->owned_port.reset();
    throw std::runtime_error("cannot open " + port);
  }
  if (!impl_->port->setBaudRate(config.baudrate)) {
    throw std::runtime_error("cannot set baud rate " + std::to_string(config.baudrate) + " on " +
                             port);
  }
  // After setBaudRate: the SDK reopens the port there.
  for (const auto& line : reduce_serial_latency(port)) {
    std::cerr << "sim2servo: " << port << ": " << line << "\n";
  }
  try {
    impl_->connect();
  } catch (const std::runtime_error& e) {
    throw std::runtime_error(std::string(e.what()) + " on " + port);
  }
}

DynamixelBus::DynamixelBus(const RobotConfig& config, dynamixel::PortHandler& port)
    : impl_(std::make_unique<Impl>(config)) {
  impl_->port = &port;
  impl_->connect();
}

DynamixelBus::~DynamixelBus() = default;

std::size_t DynamixelBus::num_joints() const { return impl_->ids.size(); }

const std::vector<DynamixelProfile>& DynamixelBus::profiles() const { return impl_->profiles; }

void DynamixelBus::read(Reading& out) {
  Impl& s = *impl_;
  const std::size_t n = s.ids.size();
  out.position.resize(n);
  out.velocity.resize(n);
  // GroupSyncRead sends the request; the replies are read one by one, as its rxPacket does, so a
  // failure names the servo.
  const int sent = s.sync_read->txPacket();
  if (sent != COMM_SUCCESS) {
    throw std::runtime_error(std::string("sync read request failed: ") +
                             s.packet->getTxRxResult(sent));
  }
  for (std::size_t i = 0; i < n; ++i) {
    std::uint8_t error = 0;
    const int result = s.packet->readRx(s.port, s.ids[i], kReadBytes, s.rx.data(), &error);
    s.check(result, error, s.ids[i], "sync read");
    const JointConfig& j = s.config.joints[i];
    const std::int32_t velocity = le32(&s.rx[0]);  // 0.229 rev/min per unit
    const std::int32_t ticks = le32(&s.rx[4]);     // signed: extended position mode can go below 0
    out.position[i] = ticks_to_rad(ticks, j, s.config.ticks_per_rev);
    out.velocity[i] = j.sign * velocity * kRpmPerUnit * 2.0 * kPi / 60.0;
  }
}

void DynamixelBus::write(const std::vector<double>& goal) {
  Impl& s = *impl_;
  if (goal.size() != s.ids.size()) throw std::invalid_argument("goal size mismatch");
  for (std::size_t i = 0; i < goal.size(); ++i) {
    const auto ticks = static_cast<std::uint32_t>(
        rad_to_ticks(goal[i], s.config.joints[i], s.config.ticks_per_rev));
    std::uint8_t* b = &s.goal_bytes[i * kGoalBytes];
    for (std::uint16_t k = 0; k < kGoalBytes; ++k)
      b[k] = static_cast<std::uint8_t>(ticks >> (8 * k));
    s.sync_write->changeParam(s.ids[i], b);
  }
  const int sent = s.sync_write->txPacket();
  if (sent != COMM_SUCCESS) {
    throw std::runtime_error(std::string("sync write failed: ") + s.packet->getTxRxResult(sent));
  }
}

}  // namespace sim2servo
