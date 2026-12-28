#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>
#include <limits>

#include "alloc_counter.hpp"
#include "sim2servo/loop.hpp"
#include "sim2servo/realtime.hpp"
#include "sim2servo/serial_latency.hpp"

using Catch::Approx;
using sim2servo::ManualClock;

namespace {

// Joints follow the last goal; each read takes `read_time` on the manual clock.
class FakeBus final : public sim2servo::Bus {
 public:
  FakeBus(ManualClock& clock, std::size_t joints, double read_time)
      : clock_(clock), state_(joints, 0.0), read_time_(read_time) {}
  [[nodiscard]] std::size_t num_joints() const override { return state_.size(); }
  void read(sim2servo::Reading& out) override {
    clock_.advance(read_time_);
    out.position = state_;
  }
  void write(const std::vector<double>& goal) override { state_ = goal; }

 private:
  ManualClock& clock_;
  std::vector<double> state_;
  double read_time_;
};

// Ramps every goal by 0.1 per tick; tick `slow_tick` takes `slow_time` to compute.
class RampController final : public sim2servo::Controller {
 public:
  RampController(ManualClock& clock, std::size_t slow_tick, double slow_time)
      : clock_(clock), slow_tick_(slow_tick), slow_time_(slow_time) {}
  void update(double /*t*/, const sim2servo::Reading& r, std::vector<double>& goal) override {
    if (tick_++ == slow_tick_) clock_.advance(slow_time_);
    goal = r.position;
    for (double& g : goal) g += 0.1;
  }

 private:
  ManualClock& clock_;
  std::size_t slow_tick_;
  double slow_time_;
  std::size_t tick_ = 0;
};

// FakeBus with sensors that records the allocation count at the start of every read.
class SensorBus final : public sim2servo::Bus {
 public:
  SensorBus(ManualClock& clock, std::size_t joints, std::size_t sensors, std::size_t ticks)
      : clock_(clock), state_(joints, 0.0), sensors_(sensors) {
    allocations.reserve(ticks);
  }
  [[nodiscard]] std::size_t num_joints() const override { return state_.size(); }
  [[nodiscard]] std::size_t num_sensors() const override { return sensors_; }
  void read(sim2servo::Reading& out) override {
    allocations.push_back(sim2servo_test::allocation_count());
    clock_.advance(0.001);
    out.position = state_;
    out.sensors.assign(sensors_, 0.5);
  }
  void write(const std::vector<double>& goal) override { state_ = goal; }
  std::vector<std::size_t> allocations;

 private:
  ManualClock& clock_;
  std::vector<double> state_;
  std::size_t sensors_;
};

}  // namespace

TEST_CASE("loop runs at the requested rate and logs every tick") {
  ManualClock clock;
  FakeBus bus(clock, 2, 0.001);
  RampController controller(clock, 1000, 0.0);
  const auto result = sim2servo::run_loop(bus, clock, controller, {"a", "b"}, {100.0, 1.0});

  REQUIRE(result.log.size() == 100);
  CHECK(result.timing.ticks == 100);
  CHECK(result.timing.overruns == 0);
  CHECK(result.timing.period_mean == Approx(0.01));
  CHECK(result.timing.period_std == Approx(0.0).margin(1e-12));
  CHECK(result.timing.read_mean == Approx(0.001));
  CHECK(result.log.t_read[10] == Approx(0.1005));  // midpoint of the read
  CHECK(result.log.t_write[10] == Approx(0.101));
  CHECK(result.log.goal_at(10, 1) == Approx(1.1));
  CHECK(result.log.position_at(10, 1) == Approx(1.0));  // read before the write
}

TEST_CASE("an overrun skips missed deadlines instead of bursting") {
  ManualClock clock;
  FakeBus bus(clock, 1, 0.001);
  RampController controller(clock, 10, 0.025);  // tick 10 starts at 0.100 and ends at 0.126
  const auto result = sim2servo::run_loop(bus, clock, controller, {"a"}, {100.0, 1.0});

  CHECK(result.timing.overruns == 1);
  CHECK(result.log.t_read[11] == Approx(0.1305));  // next free deadline is 0.130
  CHECK(result.log.size() == 98);                  // deadlines 0.11 and 0.12 were skipped
  CHECK(result.timing.period_max == Approx(0.03));
  CHECK(result.timing.compute_max == Approx(0.025));
}

TEST_CASE("compute_timing statistics") {
  const auto s = sim2servo::compute_timing({0.0, 0.01, 0.03, 0.04}, {0.001}, {0.002}, {0.003}, 1);
  CHECK(s.ticks == 4);
  CHECK(s.period_mean == Approx(0.04 / 3));
  CHECK(s.period_min == Approx(0.01));
  CHECK(s.period_max == Approx(0.02));
  CHECK(s.overruns == 1);
}

TEST_CASE("loop rejects a joint list that does not match the bus") {
  ManualClock clock;
  FakeBus bus(clock, 2, 0.0);
  RampController controller(clock, 0, 0.0);
  CHECK_THROWS_AS(sim2servo::run_loop(bus, clock, controller, {"a"}, {}), std::invalid_argument);
}

TEST_CASE("loop rejects a negative or non-finite duration and a zero or non-finite rate") {
  ManualClock clock;
  FakeBus bus(clock, 1, 0.0);
  RampController controller(clock, 0, 0.0);
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const sim2servo::LoopOptions bad : {sim2servo::LoopOptions{50.0, -1.0},
                                           {50.0, inf},
                                           {50.0, nan},
                                           {0.0, 1.0},
                                           {-50.0, 1.0},
                                           {nan, 1.0},
                                           {inf, 1.0}}) {
    CHECK_THROWS_AS(sim2servo::run_loop(bus, clock, controller, {"a"}, bad), std::invalid_argument);
  }
  CHECK(sim2servo::run_loop(bus, clock, controller, {"a"}, {50.0, 0.0}).log.t_read.empty());
}

TEST_CASE("the loop does not allocate once it is running") {
  ManualClock clock;
  SensorBus bus(clock, 3, 2, 1000);
  RampController controller(clock, 100000, 0.0);
  const auto result = sim2servo::run_loop(bus, clock, controller, {"a", "b", "c"}, {100.0, 10.0});

  REQUIRE(bus.allocations.size() == 1000);
  // Allocation count at the first read equals the count at every later read: no tick allocated.
  CHECK(bus.allocations.back() == bus.allocations.front());
  // Buffers were reserved once at their final size, not grown.
  CHECK(result.log.sensors.size() == 1000 * 2);
  CHECK(result.log.sensors.capacity() == 1000 * 2);
  CHECK(result.log.position.capacity() == 1000 * 3);
}

TEST_CASE("SteadyClock never wakes before an absolute deadline, with or without the spin") {
  for (const double spin : {0.0, 200e-6}) {
    sim2servo::SteadyClock clock(spin);
    const double t0 = clock.now();
    double worst_late = 0.0;
    for (int k = 1; k <= 20; ++k) {
      const double deadline = t0 + k * 0.002;
      clock.sleep_until(deadline);
      const double late = clock.now() - deadline;
      CHECK(late >= 0.0);
      worst_late = std::max(worst_late, late);
    }
    UNSCOPED_INFO("spin " << spin * 1e6 << " us: worst wake-up lateness " << worst_late * 1e6
                          << " us");
    clock.sleep_until(clock.now() - 1.0);  // a deadline in the past returns at once
  }
}

TEST_CASE("setup_realtime warns instead of failing") {
  const auto report = sim2servo::setup_realtime({});
#if defined(__linux__)
  // Each step either worked or left a warning (CI and containers usually lack the privileges).
  const int done = int(report.memory_locked) + int(report.fifo) + int(report.pinned);
  CHECK(done + static_cast<int>(report.warnings.size()) == 3);
  CHECK_FALSE(sim2servo::setup_realtime({200, -1}).fifo);  // priority out of range
#else
  CHECK_FALSE(report.memory_locked);  // no effect off Linux
  CHECK_FALSE(report.fifo);
  CHECK_FALSE(report.pinned);
  CHECK(report.warnings.empty());
#endif
}

TEST_CASE("reduce_serial_latency is best effort and never throws") {
  namespace fs = std::filesystem;
  // A fake sysfs and a regular file standing in for the port: no real serial port is opened.
  const fs::path dir = fs::temp_directory_path() / "sim2servo_serial_latency";
  fs::remove_all(dir);
  fs::create_directories(dir / "sysfs/ttyUSB7");
  std::ofstream(dir / "sysfs/ttyUSB7/latency_timer") << "16\n";
  std::ofstream(dir / "ttyUSB7") << "";
  const auto lines = sim2servo::reduce_serial_latency((dir / "ttyUSB7").string(), dir / "sysfs");
  int timer = 0;
  std::ifstream(dir / "sysfs/ttyUSB7/latency_timer") >> timer;
#if defined(__linux__)
  REQUIRE(lines.size() == 2);
  CHECK(lines[0] == "FTDI latency_timer 16 -> 1 ms");
  CHECK(timer == 1);
  CHECK(lines[1].rfind("ASYNC_LOW_LATENCY not supported", 0) == 0);  // not a tty
  const auto missing = sim2servo::reduce_serial_latency((dir / "nope").string(), dir / "sysfs");
  REQUIRE(missing.size() == 1);
  CHECK(missing[0].rfind("ASYNC_LOW_LATENCY: cannot open", 0) == 0);
#else
  CHECK(lines.empty());  // no effect off Linux
  CHECK(timer == 16);
#endif
  fs::remove_all(dir);
}
