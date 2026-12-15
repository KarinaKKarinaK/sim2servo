#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace sim2servo {

// Best effort, Linux only: lowers the USB serial adapter's latency for `port`. Sets the FTDI
// latency_timer to 1 ms (default 16) through sysfs when the adapter has one, and ASYNC_LOW_LATENCY
// through TIOCSSERIAL. Never throws; returns one line per step for the caller to log. Elsewhere
// it does nothing and returns no lines. `sysfs` is a parameter for tests.
std::vector<std::string> reduce_serial_latency(
    const std::string& port, const std::filesystem::path& sysfs = "/sys/bus/usb-serial/devices");

#if defined(__APPLE__)
// macOS only. Opens `port` non-blocking as raw 8N1, like FTServo_Linux's SCSerial::begin. Rates up
// to 230400 are set with tcsetattr. Faster ones (1 Mbaud for STS3215) are not termios rates on
// macOS: tcsetattr runs at 9600, then IOSSIOSPEED sets the real rate. Then IOSSDATALAT asks the
// driver to pass on received bytes within 1 ms. Returns the file descriptor. Throws
// std::runtime_error naming the failed step; a refused IOSSDATALAT only adds a line to `notes`.
int open_serial_macos(const std::string& port, int baudrate, std::vector<std::string>& notes);
#endif

}  // namespace sim2servo
