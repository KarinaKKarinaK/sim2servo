// FeetechBus against fake servos: the SDK's byte I/O is overridden, the packets are real.
#include <SCServo.h>

#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <map>
#include <vector>

#include "sim2servo/feetech_bus.hpp"
#include "sim2servo/units.hpp"

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

namespace {

struct FakeServo {
  int position = 2048;  // raw register value, bit 15 is the sign
  int speed = 0;
  int torque = 0;
};

// Parses each packet the SDK flushes, answers like STS3215 servos on one bus.
class FakeBus final : public SMS_STS {
 public:
  std::map<u8, FakeServo> servos;
  std::vector<std::vector<u8>> packets;  // every packet sent, in order
  bool corrupt_replies = false;

 protected:
  int writeSCS(unsigned char* data, int n) override {
    tx_.insert(tx_.end(), data, data + n);
    return n;
  }
  int writeSCS(unsigned char byte) override {
    tx_.push_back(byte);
    return 1;
  }
  int readSCS(unsigned char* data, int n) override { return pop(data, n); }
  int readSCS(unsigned char* data, int n, unsigned long /*timeout*/) override {
    return pop(data, n);
  }
  void rFlushSCS() override { rx_.clear(); }
  void wFlushSCS() override {
    handle(tx_);
    packets.push_back(tx_);
    tx_.clear();
  }

 private:
  std::vector<u8> tx_;
  std::deque<u8> rx_;

  int pop(unsigned char* data, int n) {
    int i = 0;
    for (; i < n && !rx_.empty(); ++i) {
      data[i] = rx_.front();
      rx_.pop_front();
    }
    return i;
  }

  static u8 checksum(const std::vector<u8>& p, std::size_t from, std::size_t to) {
    u8 sum = 0;
    for (std::size_t i = from; i < to; ++i) sum = static_cast<u8>(sum + p[i]);
    return static_cast<u8>(~sum);
  }

  void reply(u8 id, const std::vector<u8>& data) {
    std::vector<u8> p{0xff, 0xff, id, static_cast<u8>(data.size() + 2), 0};
    p.insert(p.end(), data.begin(), data.end());
    u8 sum = checksum(p, 2, p.size());
    if (corrupt_replies) sum = static_cast<u8>(sum + 1);
    p.push_back(sum);
    rx_.insert(rx_.end(), p.begin(), p.end());
  }

  void handle(const std::vector<u8>& p) {
    REQUIRE(p.size() >= 6);
    REQUIRE(p[0] == 0xff);
    REQUIRE(p[1] == 0xff);
    REQUIRE(p.size() == static_cast<std::size_t>(p[3]) + 4);
    REQUIRE(p.back() == checksum(p, 2, p.size() - 1));
    const u8 id = p[2];
    const u8 inst = p[4];
    if (inst == INST_PING || inst == INST_WRITE) {
      const auto servo = servos.find(id);
      if (servo == servos.end()) return;  // no reply: the SDK times out
      if (inst == INST_WRITE && p[5] == SMS_STS_TORQUE_ENABLE) servo->second.torque = p[6];
      reply(id, {});
    } else if (inst == INST_SYNC_READ) {
      REQUIRE(p[5] == SMS_STS_PRESENT_POSITION_L);
      REQUIRE(p[6] == 4);
      for (std::size_t i = 7; i + 1 < p.size(); ++i) {
        const auto servo = servos.find(p[i]);
        if (servo == servos.end()) continue;
        const FakeServo& s = servo->second;
        reply(p[i], {static_cast<u8>(s.position & 0xff), static_cast<u8>(s.position >> 8),
                     static_cast<u8>(s.speed & 0xff), static_cast<u8>(s.speed >> 8)});
      }
    } else if (inst == INST_SYNC_WRITE) {
      REQUIRE(p[5] == SMS_STS_ACC);
      REQUIRE(p[6] == 7);  // acc, position (2), time (2), speed (2)
      for (std::size_t i = 7; i + 8 <= p.size() - 1; i += 8) {
        servos.at(p[i]).position = p[i + 2] | (p[i + 3] << 8);
      }
    } else {
      FAIL("unexpected instruction " << static_cast<int>(inst));
    }
  }
};

sim2servo::RobotConfig so101() {
  return sim2servo::load_config(std::filesystem::path(SIM2SERVO_SOURCE_DIR) / "robots/so101.yaml");
}

FakeBus all_servos() {
  FakeBus fake;
  for (u8 id = 1; id <= 6; ++id) fake.servos[id] = FakeServo{};
  return fake;
}

}  // namespace

TEST_CASE("FeetechBus pings every servo and enables torque") {
  const auto config = so101();
  FakeBus fake = all_servos();
  sim2servo::FeetechBus bus(config, fake);
  CHECK(bus.num_joints() == 6);
  REQUIRE(fake.packets.size() == 12);  // ping + torque write per servo
  for (u8 id = 1; id <= 6; ++id) {
    CHECK(fake.packets[2 * (id - 1)][4] == INST_PING);
    CHECK(fake.servos[id].torque == 1);
  }
}

TEST_CASE("FeetechBus switches every motor off when it is destroyed") {
  const auto config = so101();
  FakeBus fake = all_servos();
  {
    sim2servo::FeetechBus bus(config, fake);
  }
  for (u8 id = 1; id <= 6; ++id) CHECK(fake.servos[id].torque == 0);
}

TEST_CASE("FeetechBus names the servo that does not answer") {
  const auto config = so101();
  FakeBus fake = all_servos();
  fake.servos.erase(3);
  CHECK_THROWS_WITH(sim2servo::FeetechBus(config, fake), ContainsSubstring("servo 3"));
}

TEST_CASE("FeetechBus reads positions and speeds in one sync read") {
  const auto config = so101();
  FakeBus fake = all_servos();
  sim2servo::FeetechBus bus(config, fake);
  fake.servos[4].position = 2048 + 1024;    // a quarter turn from the offset
  fake.servos[4].speed = (1 << 15) | 2048;  // sign bit set: -2048 ticks/s
  fake.servos[1].position = 2048 - 512;
  fake.packets.clear();

  sim2servo::Reading r;
  bus.read(r);
  REQUIRE(fake.packets.size() == 1);
  CHECK(fake.packets[0][4] == INST_SYNC_READ);
  CHECK(r.position[3] == Approx(sim2servo::kPi / 2));
  CHECK(r.velocity[3] == Approx(-sim2servo::kPi));
  CHECK(r.position[0] == Approx(-sim2servo::kPi / 4));
  CHECK(r.position[5] == Approx(0.0));
}

TEST_CASE("FeetechBus throws when a servo misses the sync read or a reply is corrupt") {
  const auto config = so101();
  FakeBus fake = all_servos();
  sim2servo::FeetechBus bus(config, fake);
  sim2servo::Reading r;
  SECTION("missing reply") {
    fake.servos.erase(5);
    CHECK_THROWS_WITH(bus.read(r), ContainsSubstring("servo 5"));
  }
  SECTION("bad checksum") {
    fake.corrupt_replies = true;
    CHECK_THROWS_WITH(bus.read(r), ContainsSubstring("servo 1"));
  }
}

TEST_CASE("FeetechBus writes all goals in one sync write, clamped to the encoder range") {
  const auto config = so101();
  FakeBus fake = all_servos();
  sim2servo::FeetechBus bus(config, fake);
  fake.packets.clear();

  bus.write({0.0, sim2servo::kPi / 2, -sim2servo::kPi / 2, 0.1, 0.0, 10.0});
  REQUIRE(fake.packets.size() == 1);
  CHECK(fake.packets[0][4] == INST_SYNC_WRITE);
  CHECK(fake.servos[1].position == 2048);
  CHECK(fake.servos[2].position == 3072);
  CHECK(fake.servos[3].position == 1024);
  CHECK(fake.servos[4].position == 2048 + 65);  // 0.1 rad = 65.19 ticks
  CHECK(fake.servos[6].position == 4095);
  CHECK_THROWS_AS(bus.write({0.0}), std::invalid_argument);
}

#if defined(__APPLE__)
#include <termios.h>
#include <unistd.h>
#include <util.h>  // openpty

#include <stdexcept>
#include <string>

#include "sim2servo/serial_latency.hpp"

namespace {

// A pseudo-terminal pair: `slave` stands in for the USB serial port. No real port is opened.
struct Pty {
  int master = -1;
  int slave = -1;
  std::string path;
  Pty() {
    std::array<char, 128> name{};
    REQUIRE(::openpty(&master, &slave, name.data(), nullptr, nullptr) == 0);
    path = name.data();
  }
  Pty(const Pty&) = delete;
  Pty& operator=(const Pty&) = delete;
  Pty(Pty&&) = delete;
  Pty& operator=(Pty&&) = delete;
  ~Pty() {
    ::close(slave);
    ::close(master);
  }
};

}  // namespace

TEST_CASE("open_serial_macos opens a port raw 8N1 at a standard rate") {
  const Pty pty;
  std::vector<std::string> notes;
  const int fd = sim2servo::open_serial_macos(pty.path, 115200, notes);
  REQUIRE(fd >= 0);
  termios tio{};
  REQUIRE(::tcgetattr(fd, &tio) == 0);
  CHECK(::cfgetospeed(&tio) == 115200);
  CHECK((tio.c_cflag & CSIZE) == CS8);
  CHECK((tio.c_cflag & (PARENB | CSTOPB)) == 0);
  CHECK((tio.c_lflag & (ICANON | ECHO)) == 0);
  REQUIRE(notes.size() == 1);  // IOSSDATALAT: set, or a line saying why not
  CHECK_THAT(notes[0], ContainsSubstring("IOSSDATALAT"));

  const std::array<u8, 3> packet{0xff, 0xff, 0x01};
  REQUIRE(::write(pty.master, packet.data(), packet.size()) == 3);
  std::array<u8, 3> got{};
  REQUIRE(::read(fd, got.data(), got.size()) == 3);
  CHECK(got == packet);
  ::close(fd);
}

TEST_CASE("open_serial_macos names the step that failed") {
  std::vector<std::string> notes;
  // 1 Mbaud goes through IOSSIOSPEED, which a pseudo-terminal does not support; a USB adapter does.
  const Pty pty;
  CHECK_THROWS_WITH(sim2servo::open_serial_macos(pty.path, 1000000, notes),
                    ContainsSubstring("IOSSIOSPEED 1000000 baud"));
  CHECK_THROWS_WITH(sim2servo::open_serial_macos("/dev/sim2servo-no-such-port", 1000000, notes),
                    ContainsSubstring("open"));
}

TEST_CASE("FeetechBus on macOS says which port it cannot open") {
  const auto config = so101();
  CHECK_THROWS_WITH(sim2servo::FeetechBus(config, "/dev/sim2servo-no-such-port"),
                    ContainsSubstring("cannot open /dev/sim2servo-no-such-port"));
}
#endif
