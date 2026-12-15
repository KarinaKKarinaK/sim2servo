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
#elif defined(__APPLE__)
#include <IOKit/serial/ioss.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>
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

#if defined(__APPLE__)
int open_serial_macos(const std::string& port, int baudrate, std::vector<std::string>& notes) {
  if (baudrate <= 0) throw std::runtime_error("bad baud rate " + std::to_string(baudrate));
  const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) throw std::runtime_error(std::string("open: ") + std::strerror(errno));
  const auto fail = [fd](const std::string& step) {
    const std::string why = std::strerror(errno);
    ::close(fd);
    throw std::runtime_error(step + ": " + why);
  };
  termios tio{};
  if (::tcgetattr(fd, &tio) != 0) fail("tcgetattr");
  ::cfmakeraw(&tio);
  tio.c_cflag &= ~static_cast<tcflag_t>(PARENB | CSTOPB | CSIZE);
  tio.c_cflag |= CS8 | CREAD | CLOCAL;
  // On macOS a termios speed is the baud rate itself, so a standard rate needs no table.
  const bool standard = baudrate <= 230400;
  const auto termios_rate = static_cast<speed_t>(standard ? baudrate : 9600);
  if (::cfsetispeed(&tio, termios_rate) != 0 || ::cfsetospeed(&tio, termios_rate) != 0) {
    fail("baud rate " + std::to_string(baudrate));
  }
  if (::tcsetattr(fd, TCSANOW, &tio) != 0) fail("tcsetattr");
  if (!standard) {
    auto speed = static_cast<speed_t>(baudrate);
    if (::ioctl(fd, IOSSIOSPEED, &speed) != 0) {
      fail("IOSSIOSPEED " + std::to_string(baudrate) + " baud");
    }
  }
  unsigned long latency_us = 1000;  // NOLINT(google-runtime-int): the ioctl takes unsigned long
  if (::ioctl(fd, IOSSDATALAT, &latency_us) == 0) {
    notes.emplace_back("IOSSDATALAT set to 1 ms");
  } else {
    notes.push_back(std::string("cannot set IOSSDATALAT (") + std::strerror(errno) + ")");
  }
  return fd;
}
#endif

}  // namespace sim2servo
