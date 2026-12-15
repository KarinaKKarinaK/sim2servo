#pragma once

#include <string>
#include <vector>

namespace sim2servo {

struct RealtimeOptions {
  int priority = 80;  // SCHED_FIFO priority, 1 to 99
  int cpu = -1;       // core to pin the calling thread to; -1 picks the last core
};

// What setup_realtime managed to do. Each step that failed adds a warning; nothing throws.
struct RealtimeReport {
  bool memory_locked = false;
  bool fifo = false;
  bool pinned = false;
  std::vector<std::string> warnings;
};

// Linux only: mlockall(MCL_CURRENT | MCL_FUTURE) and a stack prefault, SCHED_FIFO for the calling
// thread, and pins the calling thread to one core. Needs CAP_SYS_NICE / CAP_IPC_LOCK or rtprio and
// memlock limits; without them each step is skipped with a warning. Call it on the thread that
// will run the loop. Elsewhere it does nothing and returns an empty report.
RealtimeReport setup_realtime(const RealtimeOptions& options = {});

}  // namespace sim2servo
