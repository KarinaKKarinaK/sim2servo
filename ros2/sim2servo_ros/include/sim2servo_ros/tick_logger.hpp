#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "sim2servo/loop.hpp"

namespace sim2servo_ros {

// Records one row per ros2_control cycle in sim2servo's run CSV format (sim2servo/log.hpp):
// t and angle_* from read(), t_command and command_* from the write() that follows. Memory is
// reserved in start(); once max_ticks rows are recorded, later ticks are dropped. Nothing touches
// the disk until write().
class TickLogger {
 public:
  void start(const std::vector<std::string>& joints, std::size_t max_ticks);
  void begin_tick(double t_read, const std::vector<double>& position);
  void end_tick(double t_write, const std::vector<double>& goal);
  // Writes complete rows to `path`. Throws std::runtime_error if the file cannot be written.
  void write(const std::filesystem::path& path);
  [[nodiscard]] std::size_t size() const { return log_.t_write.size(); }
  [[nodiscard]] bool dropped() const { return dropped_; }

 private:
  sim2servo::Log log_;
  std::size_t max_ticks_ = 0;
  bool open_ = false;  // a read has been recorded and waits for its write
  bool dropped_ = false;
};

}  // namespace sim2servo_ros
