// FeetechBus on Feetech's FTServo_Linux SDK (MIT, https://github.com/ftservo/FTServo_Linux).
// Not yet tested on hardware.
#include "sim2servo/feetech_bus.hpp"

#include <SCServo.h>

#include <array>

#include <stdexcept>

#include "sim2servo/units.hpp"

namespace sim2servo {

struct FeetechBus::Impl {
  static constexpr u8 kReadBytes = 4;      // present position (2) + present speed (2)
  static constexpr u32 kReadTimeoutMs = 5;  // sync read reply window

  const RobotConfig& config;
  SMS_STS sms;
  std::vector<u8> ids;
  std::vector<s16> goal_ticks;
  std::vector<u16> speed;  // 0: no speed limit
  std::vector<u8> acc;     // 0: no acceleration limit
  std::array<u8, kReadBytes> rx{};

  explicit Impl(const RobotConfig& c) : config(c) {}
};

FeetechBus::FeetechBus(const RobotConfig& config, const std::string& port)
    : impl_(std::make_unique<Impl>(config)) {
  Impl& s = *impl_;
  for (const auto& j : config.joints) s.ids.push_back(static_cast<u8>(j.id));
  const std::size_t n = s.ids.size();
  s.goal_ticks.resize(n);
  s.speed.assign(n, 0);
  s.acc.assign(n, 0);

  if (!s.sms.begin(config.baudrate, port.c_str())) throw std::runtime_error("cannot open " + port);
  for (const u8 id : s.ids) {
    if (s.sms.Ping(id) == -1) {
      s.sms.end();
      throw std::runtime_error("servo " + std::to_string(id) + " did not answer on " + port);
    }
    s.sms.EnableTorque(id, 1);
  }
  s.sms.syncReadBegin(static_cast<u8>(n), Impl::kReadBytes, Impl::kReadTimeoutMs);
}

FeetechBus::~FeetechBus() {
  impl_->sms.syncReadEnd();
  impl_->sms.end();
}

std::size_t FeetechBus::num_joints() const { return impl_->ids.size(); }

void FeetechBus::read(Reading& out) {
  Impl& s = *impl_;
  const std::size_t n = s.ids.size();
  out.position.resize(n);
  out.velocity.resize(n);
  s.sms.syncReadPacketTx(s.ids.data(), static_cast<u8>(n), SMS_STS_PRESENT_POSITION_L,
                         Impl::kReadBytes);
  for (std::size_t i = 0; i < n; ++i) {
    if (s.sms.syncReadPacketRx(s.ids[i], s.rx.data()) == 0) {
      throw std::runtime_error("sync read failed for servo " + std::to_string(s.ids[i]));
    }
    const JointConfig& j = s.config.joints[i];
    const int ticks = s.sms.syncReadRxPacketToWrod(15);  // bit 15 is the sign bit
    const int speed = s.sms.syncReadRxPacketToWrod(15);  // ticks per second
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
  s.sms.SyncWritePosEx(s.ids.data(), static_cast<u8>(s.ids.size()), s.goal_ticks.data(),
                       s.speed.data(), s.acc.data());
}

}  // namespace sim2servo
