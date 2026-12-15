#pragma once

#include <memory>
#include <string>
#include <vector>

#include "sim2servo/bus.hpp"
#include "sim2servo/config.hpp"

namespace sim2servo {

// Bus for Feetech STS/SMS servos (STS3215) on Feetech's FTServo_Linux SDK. One sync read of
// position and speed and one sync write of goal positions per tick. Linux only.
// Not yet tested on hardware.
class FeetechBus final : public Bus {
 public:
  FeetechBus(const RobotConfig& config, const std::string& port);
  ~FeetechBus() override;
  FeetechBus(const FeetechBus&) = delete;
  FeetechBus& operator=(const FeetechBus&) = delete;
  FeetechBus(FeetechBus&&) = delete;
  FeetechBus& operator=(FeetechBus&&) = delete;

  [[nodiscard]] std::size_t num_joints() const override;
  void read(Reading& out) override;
  void write(const std::vector<double>& goal) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace sim2servo
