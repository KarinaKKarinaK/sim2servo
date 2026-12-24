#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "sim2servo/units.hpp"

namespace sim2servo {

// One joint of ActuatorID's firmware-emulating servo model (a values file with model = "firmware"):
// the servo's registers and the fitted motor. Registers are in the servo's own units (encoder
// counts, 0.1 % duty), the motor in SI units (N m, N m s/rad, s, kg m^2, rad/s^2).
struct FirmwareJoint {
  std::string joint;
  int p = 16;  // registers 21 and 22: drive = p * e / 4 + d * de / 8, in 0.1 % duty
  int d = 32;
  int bias = 16;    // register 24, start force, added as bias * sign(drive)
  int dead_cw = 1;  // registers 26 and 27, dead zone in counts
  int dead_ccw = 1;
  int torque_limit = 1000;  // register 48, largest drive in 0.1 %
  double acceleration = std::numeric_limits<double>::infinity();  // goal ramp, inf: none
  double tau = 0.0;   // torque at full drive and the nominal supply voltage
  double kemf = 0.0;  // back-EMF
  double damping = 0.0;
  double friction = 0.0;
  double limit = std::numeric_limits<double>::infinity();  // torque limit of the motor
  double delay = 0.0;
  double armature = 0.0;
};

struct FirmwareValues {
  std::vector<FirmwareJoint> joints;
  int d_period = 10;                     // ticks between updates of the D term's error change
  double counts = 4096.0 / (2.0 * kPi);  // encoder counts per radian
};

// The servo firmware's position loop runs at 1 kHz.
inline constexpr double kFirmwareTick = 0.001;

// The position loop of ActuatorID's firmware model (src/firmware.jl, simulate_firmware), one tick
// at a time, for any simulator. Per joint and tick: the command goes through the acceleration ramp
// and the delay; the error in whole encoder counts (round half to even, as Julia's round) through
// the dead zone; drive = p * e / 4 + d * de / 8 with de refreshed every d_period ticks, plus
// bias * sign, clamped to torque_limit; motor torque = clamp(tau * drive / 1000 - kemf * v,
// +-limit). Damping, friction and armature are the simulator's job (MujocoBus puts them on the
// joint).
//
// The ramp output of a tick is from the commands before it, and the delay interpolates linearly
// between ticks, both as simulate_firmware does on a log sampled at 1 kHz. Commands are held
// between writes, as on a real servo. tick() does not allocate.
class FirmwareLoop {
 public:
  explicit FirmwareLoop(FirmwareValues values);

  // Forget the history; the next tick starts the ramp from `position` (one per joint).
  void reset(const std::vector<double>& position);
  // One tick. `goal`, `position` and `velocity` hold one value per joint (rad, rad/s); writes the
  // motor torque of each joint (N m) to `torque`. Call reset() first.
  void tick(const double* goal, const double* position, const double* velocity, double* torque);

  [[nodiscard]] std::size_t num_joints() const { return values_.joints.size(); }
  [[nodiscard]] const FirmwareValues& values() const { return values_; }
  // Drive of each joint on the last tick, -1 to 1 (register units / 1000).
  [[nodiscard]] const std::vector<double>& duty() const { return duty_; }

 private:
  struct State {
    double ramp_goal = 0.0;
    double ramp_speed = 0.0;
    std::vector<double> history;  // ramped goals of the last ticks, a ring
    std::size_t whole = 0;        // the delay in whole ticks
    double part = 0.0;            // and the rest, as a fraction of a tick
    double last = 0.0;            // error at the last D refresh
    double change = 0.0;          // error change used by the D term
  };

  FirmwareValues values_;
  std::vector<State> state_;
  std::vector<double> duty_;
  std::uint64_t ticks_ = 0;
  bool started_ = false;
};

}  // namespace sim2servo
