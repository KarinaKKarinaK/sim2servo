#include "sim2servo/realtime.hpp"

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#endif

namespace sim2servo {

#if defined(__linux__)
namespace {

std::string why(int err) { return std::string(std::strerror(err)); }

// Touches stack pages now so the loop does not page-fault on them later.
void prefault_stack() {
  constexpr std::size_t kBytes = 256 * 1024;
  unsigned char buffer[kBytes];
  volatile unsigned char* page = buffer;  // volatile, so the writes are not optimized away
  for (std::size_t i = 0; i < kBytes; i += 4096) page[i] = 0;
}

}  // namespace

RealtimeReport setup_realtime(const RealtimeOptions& options) {
  RealtimeReport report;
  if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
    report.memory_locked = true;
    prefault_stack();
  } else {
    report.warnings.push_back("mlockall failed (" + why(errno) +
                              "); raise 'memlock' in /etc/security/limits.conf or run with "
                              "CAP_IPC_LOCK");
  }

  sched_param param{};
  param.sched_priority = options.priority;
  const int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
  if (err == 0) {
    report.fifo = true;
  } else {
    report.warnings.push_back("SCHED_FIFO priority " + std::to_string(options.priority) +
                              " failed (" + why(err) +
                              "); set 'rtprio' in /etc/security/limits.conf or run with "
                              "CAP_SYS_NICE");
  }

  const long cores = sysconf(_SC_NPROCESSORS_ONLN);
  const int cpu = options.cpu >= 0 ? options.cpu : static_cast<int>(cores > 0 ? cores - 1 : 0);
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  const int pin_err = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
  if (pin_err == 0) {
    report.pinned = true;
  } else {
    report.warnings.push_back("pinning to CPU " + std::to_string(cpu) + " failed (" + why(pin_err) +
                              ")");
  }
  return report;
}

#else

RealtimeReport setup_realtime(const RealtimeOptions& /*options*/) { return {}; }

#endif

}  // namespace sim2servo
