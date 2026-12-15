// FeetechBus on Feetech's FTServo_Linux SDK (MIT, https://github.com/ftservo/FTServo_Linux).
// Not yet tested on hardware.
#include "sim2servo/feetech_bus.hpp"

#include <SCServo.h>
#include <unistd.h>

#include <array>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "sim2servo/serial_latency.hpp"
#include "sim2servo/units.hpp"

namespace sim2servo {

namespace {

// SCSerial::end() sets fd to -1 before closing it, so the port is never closed. Close it here.
// On macOS the port is opened here too: SCSerial::begin only knows Linux termios rates.
class SerialSdk final : public SMS_STS {
 public:
  // Returns lines to log. Throws if the port cannot be opened.
  std::vector<std::string> open_port(int baudrate, const std::string& port) {
#if defined(__APPLE__)
    std::vector<std::string> notes;
    try {
      fd = open_serial_macos(port, baudrate, notes);
    } catch (const std::runtime_error& e) {
      throw std::runtime_error("cannot open " + port + ": " + e.what());
    }
    return notes;
#else
    if (!begin(baudrate, port.c_str())) throw std::runtime_error("cannot open " + port);
    return reduce_serial_latency(port);
#endif
  }
  void close_port() {
    if (fd >= 0) ::close(fd);
    fd = -1;
  }
};

}  // namespace

struct FeetechBus::Impl {
  static constexpr u8 kReadBytes = 4;       // present position (2) + present speed (2)
  static constexpr u32 kReadTimeoutMs = 5;  // sync read reply window

  const RobotConfig& config;
  std::unique_ptr<SerialSdk> serial;  // set when the bus opened the port itself
  SMS_STS* sms = nullptr;
  bool sync_read = false;
  std::vector<u8> ids;
  std::vector<u8> enabled;  // servos whose torque this bus switched on
  std::vector<s16> goal_ticks;
  std::vector<u16> speed;  // 0: no speed limit
  std::vector<u8> acc;     // 0: no acceleration limit
  std::array<u8, kReadBytes> rx{};

  explicit Impl(const RobotConfig& c) : config(c) {}
  Impl(const Impl&) = delete;
  Impl& operator=(const Impl&) = delete;
  Impl(Impl&&) = delete;
  Impl& operator=(Impl&&) = delete;
  // Also runs when the constructor throws, so a failed ping still closes the port. Switches off
  // every motor it switched on, so the arm is never left holding a pose after the program ends.
  ~Impl() {
    for (const u8 id : enabled) sms->EnableTorque(id, 0);
    if (sync_read) sms->syncReadEnd();
    if (serial) serial->close_port();
  }

  // Pings every servo, enables torque, allocates the sync read buffer.
  void connect() {
    for (const auto& j : config.joints) ids.push_back(static_cast<u8>(j.id));
    const std::size_t n = ids.size();
    goal_ticks.resize(n);
    speed.assign(n, 0);
    acc.assign(n, 0);
    for (const u8 id : ids) {
      if (sms->Ping(id) == -1) {
        throw std::runtime_error("servo " + std::to_string(id) + " did not answer");
      }
      sms->EnableTorque(id, 1);
      enabled.push_back(id);
    }
    sms->syncReadBegin(static_cast<u8>(n), kReadBytes, kReadTimeoutMs);
    sync_read = true;
  }
};

FeetechBus::FeetechBus(const RobotConfig& config, const std::string& port)
    : impl_(std::make_unique<Impl>(config)) {
  impl_->serial = std::make_unique<SerialSdk>();
  impl_->sms = impl_->serial.get();
  std::vector<std::string> notes;
  try {
    notes = impl_->serial->open_port(config.baudrate, port);
  } catch (const std::runtime_error&) {
    impl_->serial.reset();
    throw;
  }
  for (const auto& line : notes) {
    std::cerr << "sim2servo: " << port << ": " << line << "\n";
  }
  try {
    impl_->connect();
  } catch (const std::runtime_error& e) {
    throw std::runtime_error(std::string(e.what()) + " on " + port);
  }
}

FeetechBus::FeetechBus(const RobotConfig& config, SMS_STS& sdk)
    : impl_(std::make_unique<Impl>(config)) {
  impl_->sms = &sdk;
  impl_->connect();
}

FeetechBus::~FeetechBus() = default;

std::size_t FeetechBus::num_joints() const { return impl_->ids.size(); }

void FeetechBus::read(Reading& out) {
  Impl& s = *impl_;
  const std::size_t n = s.ids.size();
  out.position.resize(n);
  out.velocity.resize(n);
  s.sms->syncReadPacketTx(s.ids.data(), static_cast<u8>(n), SMS_STS_PRESENT_POSITION_L,
                          Impl::kReadBytes);
  for (std::size_t i = 0; i < n; ++i) {
    if (s.sms->syncReadPacketRx(s.ids[i], s.rx.data()) == 0) {
      throw std::runtime_error("sync read failed for servo " + std::to_string(s.ids[i]));
    }
    const JointConfig& j = s.config.joints[i];
    const int ticks = s.sms->syncReadRxPacketToWrod(15);  // bit 15 is the sign bit
    const int speed = s.sms->syncReadRxPacketToWrod(15);  // ticks per second
    out.position[i] = ticks_to_rad(ticks, j, s.config.ticks_per_rev);
    out.velocity[i] = j.sign * speed * 2.0 * kPi / s.config.ticks_per_rev;
  }
}

void FeetechBus::write(const std::vector<double>& goal) {
  Impl& s = *impl_;
  if (goal.size() != s.ids.size()) throw std::invalid_argument("goal size mismatch");
  for (std::size_t i = 0; i < goal.size(); ++i) {
    const JointConfig& j = s.config.joints[i];
    s.goal_ticks[i] = static_cast<s16>(rad_to_ticks(goal[i], j, s.config.ticks_per_rev));
  }
  s.sms->SyncWritePosEx(s.ids.data(), static_cast<u8>(s.ids.size()), s.goal_ticks.data(),
                        s.speed.data(), s.acc.data());
}

}  // namespace sim2servo
