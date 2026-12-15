#include "sim2servo_ros/tick_logger.hpp"

#include <algorithm>
#include <fstream>
#include <stdexcept>

#include "sim2servo/log.hpp"

namespace sim2servo_ros {

void TickLogger::start(const std::vector<std::string>& joints, std::size_t max_ticks) {
  log_ = sim2servo::Log{};
  log_.joints = joints;
  max_ticks_ = max_ticks;
  log_.t_read.reserve(max_ticks);
  log_.t_write.reserve(max_ticks);
  log_.position.reserve(max_ticks * joints.size());
  log_.goal.reserve(max_ticks * joints.size());
  open_ = false;
  dropped_ = false;
}

void TickLogger::begin_tick(double t_read, const std::vector<double>& position) {
  const std::size_t nj = log_.joints.size();
  if (open_) {  // two reads in a row: keep the latest
    log_.t_read.back() = t_read;
    std::copy(position.begin(), position.end(), log_.position.end() - static_cast<long>(nj));
    return;
  }
  if (log_.t_read.size() >= max_ticks_) {
    dropped_ = true;
    return;
  }
  log_.t_read.push_back(t_read);
  log_.position.insert(log_.position.end(), position.begin(), position.begin() + nj);
  open_ = true;
}

void TickLogger::end_tick(double t_write, const std::vector<double>& goal) {
  if (!open_) return;
  log_.t_write.push_back(t_write);
  log_.goal.insert(log_.goal.end(), goal.begin(), goal.begin() + log_.joints.size());
  open_ = false;
}

void TickLogger::write(const std::filesystem::path& path) {
  if (open_) {  // drop the read that has no write yet
    log_.t_read.pop_back();
    log_.position.resize(log_.t_read.size() * log_.joints.size());
    open_ = false;
  }
  if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot open " + path.string());
  sim2servo::write_csv(log_, out);
  if (!out) throw std::runtime_error("cannot write " + path.string());
}

}  // namespace sim2servo_ros
