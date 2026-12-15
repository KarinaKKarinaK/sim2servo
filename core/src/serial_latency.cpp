#include "sim2servo/serial_latency.hpp"

#if defined(__linux__)
#include <fcntl.h>
#include <linux/serial.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <fstream>
#include <system_error>
#endif

namespace sim2servo {

#if defined(__linux__)
namespace {

std::string why(int err) { return std::strerror(err); }

void ftdi_latency_timer(const std::filesystem::path& file, std::vector<std::string>& out) {
  int ms = 0;
  {
    std::ifstream in(file);
    if (!(in >> ms)) return;
  }
  if (ms <= 1) {
    out.push_back("FTDI latency_timer is " + std::to_string(ms) + " ms");
    return;
  }
  std::ofstream write(file);
  write << "1\n";
  write.flush();
  if (write) {
    out.push_back("FTDI latency_timer " + std::to_string(ms) + " -> 1 ms");
  } else {
    out.push_back("cannot set FTDI latency_timer (" + std::to_string(ms) + " ms, " + why(errno) +
                  "); see docs/DESIGN.md, Serial latency");
  }
}

void async_low_latency(const std::string& port, std::vector<std::string>& out) {
  const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    out.push_back("ASYNC_LOW_LATENCY: cannot open " + port + " (" + why(errno) + ")");
    return;
  }
  serial_struct serial{};
  if (::ioctl(fd, TIOCGSERIAL, &serial) != 0) {
    out.push_back("ASYNC_LOW_LATENCY not supported by this driver (" + why(errno) + ")");
  } else if ((serial.flags & ASYNC_LOW_LATENCY) != 0) {
    out.push_back("ASYNC_LOW_LATENCY already set");
  } else {
    serial.flags |= ASYNC_LOW_LATENCY;
    if (::ioctl(fd, TIOCSSERIAL, &serial) == 0) {
      out.push_back("ASYNC_LOW_LATENCY set");
    } else {
      out.push_back("cannot set ASYNC_LOW_LATENCY (" + why(errno) + ")");
    }
  }
  ::close(fd);
}

}  // namespace

std::vector<std::string> reduce_serial_latency(const std::string& port,
                                               const std::filesystem::path& sysfs) {
  std::vector<std::string> out;
  std::error_code ec;
  // /dev/serial/by-id/... links resolve to /dev/ttyUSB0, whose sysfs entry is ttyUSB0.
  const auto device = std::filesystem::canonical(port, ec);
  const auto name = (ec ? std::filesystem::path(port) : device).filename();
  const auto timer = sysfs / name / "latency_timer";
  if (std::filesystem::exists(timer, ec)) ftdi_latency_timer(timer, out);
  async_low_latency(port, out);
  return out;
}

#else

std::vector<std::string> reduce_serial_latency(const std::string& /*port*/,
                                               const std::filesystem::path& /*sysfs*/) {
  return {};
}

#endif

}  // namespace sim2servo
