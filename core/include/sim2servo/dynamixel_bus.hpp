#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "sim2servo/bus.hpp"
#include "sim2servo/config.hpp"

namespace dynamixel {
class PortHandler;  // DynamixelSDK serial port (dynamixel_sdk.h)
}

namespace sim2servo {

// Firmware motion profile of one servo, read when the bus connects. The servo shapes every goal
// with it, so a model of the actuator needs it.
struct DynamixelProfile {
  int id = 0;
  int operating_mode = 0;          // 3 position, 4 extended position, 5 current-based position
  int drive_mode = 0;              // bit 2 set: time-based profile
  std::uint32_t acceleration = 0;  // Profile Acceleration register, 0: no limit
  std::uint32_t velocity = 0;      // Profile Velocity register, 0: no limit

  [[nodiscard]] bool time_based() const { return (drive_mode & 0x04) != 0; }
  // Velocity-based profile only: register values in rad/s^2 and rad/s (0 when unlimited).
  [[nodiscard]] double acceleration_rad_s2() const;
  [[nodiscard]] double velocity_rad_s() const;
};

// One line with the raw registers and their units, for the run output.
[[nodiscard]] std::string describe(const DynamixelProfile& profile);

// Bus for Dynamixel X-series servos (XL330, XL430, XM430) on ROBOTIS' DynamixelSDK, Protocol 2.0.
// One sync read of present velocity and position and one sync write of goal positions per tick.
// Not yet tested on hardware.
class DynamixelBus final : public Bus {
 public:
  // Opens the serial port, pings every servo, checks it is in a position mode, reads its motion
  // profile and enables torque. Does not change any EEPROM setting.
  DynamixelBus(const RobotConfig& config, const std::string& port);
  // Same, on a port that is already open and outlives the bus. The SDK does all byte I/O through
  // the virtual PortHandler methods; tests pass a fake port that answers like servos.
  DynamixelBus(const RobotConfig& config, dynamixel::PortHandler& port);
  ~DynamixelBus() override;
  DynamixelBus(const DynamixelBus&) = delete;
  DynamixelBus& operator=(const DynamixelBus&) = delete;
  DynamixelBus(DynamixelBus&&) = delete;
  DynamixelBus& operator=(DynamixelBus&&) = delete;

  [[nodiscard]] std::size_t num_joints() const override;
  void read(Reading& out) override;
  void write(const std::vector<double>& goal) override;

  // One per joint, in joint order.
  [[nodiscard]] const std::vector<DynamixelProfile>& profiles() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace sim2servo
