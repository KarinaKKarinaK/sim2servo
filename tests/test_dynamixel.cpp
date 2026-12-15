// DynamixelBus against fake servos: the SDK's port I/O is overridden, the packets are real.
// Byte sequences marked "e-manual" are the Protocol 2.0 examples from
// https://emanual.robotis.com/docs/en/dxl/protocol2/ (Ping, Read, Write, Sync Read, Sync Write).
#include <dynamixel_sdk.h>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <map>
#include <string>
#include <vector>

#include "sim2servo/dynamixel_bus.hpp"
#include "sim2servo/units.hpp"

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using Bytes = std::vector<std::uint8_t>;

namespace {

// CRC-16 of Protocol 2.0 (polynomial 0x8005, initial value 0, not reflected), written here
// independently of the SDK's table.
std::uint16_t crc16(const Bytes& p, std::size_t n) {
  std::uint16_t crc = 0;
  for (std::size_t i = 0; i < n; ++i) {
    crc = static_cast<std::uint16_t>(crc ^ (p[i] << 8));
    for (int bit = 0; bit < 8; ++bit) {
      crc = static_cast<std::uint16_t>((crc & 0x8000) ? (crc << 1) ^ 0x8005 : crc << 1);
    }
  }
  return crc;
}

struct FakeServo {
  std::map<int, std::uint8_t> regs;  // control table, unset registers read as 0

  void set(int address, std::uint32_t value, int size) {
    for (int k = 0; k < size; ++k) regs[address + k] = static_cast<std::uint8_t>(value >> (8 * k));
  }
  [[nodiscard]] std::uint32_t get(int address, int size) const {
    std::uint32_t value = 0;
    for (int k = 0; k < size; ++k) {
      const auto r = regs.find(address + k);
      if (r != regs.end()) value |= static_cast<std::uint32_t>(r->second) << (8 * k);
    }
    return value;
  }
};

FakeServo x_series(int position) {
  FakeServo s;
  s.set(0, 1060, 2);  // model number: XL430-W250
  s.set(6, 0x26, 1);  // firmware version
  s.set(11, 3, 1);    // operating mode: position
  s.set(132, static_cast<std::uint32_t>(position), 4);
  return s;
}

// Parses each packet the SDK writes and answers like X-series servos on one bus.
class FakePort final : public dynamixel::PortHandler {
 public:
  std::map<std::uint8_t, FakeServo> servos;
  std::vector<Bytes> packets;  // every packet sent, in order
  std::vector<Bytes> replies;  // every status packet sent back, in order
  bool corrupt_replies = false;
  std::uint8_t status_error = 0;

  FakePort() { is_using_ = false; }

  bool openPort() override { return true; }
  void closePort() override {}
  void clearPort() override { rx_.clear(); }
  void setPortName(const char* /*name*/) override {}
  char* getPortName() override { return name_; }
  bool setBaudRate(const int /*baudrate*/) override { return true; }
  int getBaudRate() override { return 1000000; }
  int getBytesAvailable() override { return static_cast<int>(rx_.size()); }
  int readPort(std::uint8_t* packet, int length) override {
    int i = 0;
    for (; i < length && !rx_.empty(); ++i) {
      packet[i] = rx_.front();
      rx_.pop_front();
    }
    return i;
  }
  int writePort(std::uint8_t* packet, int length) override {
    const Bytes p(packet, packet + length);
    packets.push_back(p);
    handle(p);
    return length;
  }
  void setPacketTimeout(std::uint16_t /*packet_length*/) override {}
  void setPacketTimeout(double /*msec*/) override {}
  bool isPacketTimeout() override { return rx_.empty(); }  // nothing more is coming

 private:
  std::deque<std::uint8_t> rx_;
  char name_[5] = "fake";

  static int word(const Bytes& p, std::size_t i) { return p[i] | (p[i + 1] << 8); }

  void reply(std::uint8_t id, const Bytes& params) {
    const auto length = static_cast<int>(params.size() + 4);  // instruction, error, CRC
    Bytes p{0xff,
            0xff,
            0xfd,
            0x00,
            id,
            static_cast<std::uint8_t>(length & 0xff),
            static_cast<std::uint8_t>(length >> 8),
            0x55,
            status_error};
    p.insert(p.end(), params.begin(), params.end());
    std::uint16_t crc = crc16(p, p.size());
    if (corrupt_replies) crc = static_cast<std::uint16_t>(crc + 1);
    p.push_back(static_cast<std::uint8_t>(crc & 0xff));
    p.push_back(static_cast<std::uint8_t>(crc >> 8));
    replies.push_back(p);
    rx_.insert(rx_.end(), p.begin(), p.end());
  }

  Bytes read_regs(const FakeServo& s, int address, int length) {
    Bytes out;
    for (int k = 0; k < length; ++k)
      out.push_back(static_cast<std::uint8_t>(s.get(address + k, 1)));
    return out;
  }

  void handle(const Bytes& p) {
    REQUIRE(p.size() >= 10);
    REQUIRE(p[0] == 0xff);
    REQUIRE(p[1] == 0xff);
    REQUIRE(p[2] == 0xfd);
    REQUIRE(p[3] == 0x00);
    REQUIRE(p.size() == static_cast<std::size_t>(word(p, 5)) + 7);
    REQUIRE(word(p, p.size() - 2) == crc16(p, p.size() - 2));
    const std::uint8_t id = p[4];
    const std::uint8_t inst = p[7];
    const std::size_t end = p.size() - 2;                // parameters run up to the CRC
    if (inst == 0x01 || inst == 0x02 || inst == 0x03) {  // ping, read, write
      const auto servo = servos.find(id);
      if (servo == servos.end()) return;  // no reply: the SDK times out
      FakeServo& s = servo->second;
      if (inst == 0x01) {
        reply(id, {static_cast<std::uint8_t>(s.get(0, 1)), static_cast<std::uint8_t>(s.get(1, 1)),
                   static_cast<std::uint8_t>(s.get(6, 1))});
      } else if (inst == 0x02) {
        reply(id, read_regs(s, word(p, 8), word(p, 10)));
      } else {
        for (std::size_t i = 10; i < end; ++i)
          s.set(word(p, 8) + static_cast<int>(i - 10), p[i], 1);
        reply(id, {});
      }
    } else if (inst == 0x82) {  // sync read
      REQUIRE(id == 0xfe);
      for (std::size_t i = 12; i < end; ++i) {
        const auto servo = servos.find(p[i]);
        if (servo == servos.end()) continue;
        reply(p[i], read_regs(servo->second, word(p, 8), word(p, 10)));
      }
    } else if (inst == 0x83) {  // sync write: no reply
      REQUIRE(id == 0xfe);
      const int address = word(p, 8);
      const auto length = static_cast<std::size_t>(word(p, 10));
      REQUIRE((end - 12) % (length + 1) == 0);
      for (std::size_t i = 12; i < end; i += length + 1) {
        FakeServo& s = servos.at(p[i]);
        for (std::size_t k = 0; k < length; ++k)
          s.set(address + static_cast<int>(k), p[i + 1 + k], 1);
      }
    } else {
      FAIL("unexpected instruction " << static_cast<int>(inst));
    }
  }
};

Bytes hex(const std::string& text) {
  Bytes out;
  for (std::size_t i = 0; i + 1 < text.size(); i += 3) {
    out.push_back(static_cast<std::uint8_t>(std::stoi(text.substr(i, 2), nullptr, 16)));
  }
  return out;
}

sim2servo::RobotConfig koch() {
  return sim2servo::load_config(std::filesystem::path(SIM2SERVO_SOURCE_DIR) /
                                "robots/koch_follower.yaml");
}

FakePort all_servos() {
  FakePort fake;
  for (std::uint8_t id = 1; id <= 6; ++id) fake.servos[id] = x_series(2048);
  return fake;
}

constexpr double kRadPerUnit = 0.229 * 2.0 * sim2servo::kPi / 60.0;  // velocity unit in rad/s

}  // namespace

TEST_CASE("Protocol 2.0 packets match the e-manual examples") {
  dynamixel::PacketHandler* ph = dynamixel::PacketHandler::getPacketHandler(2.0);
  FakePort fake;
  fake.servos[1] = x_series(166);
  fake.servos[1].set(0, 1030, 2);  // the e-manual's ping reply is from model 1030 (XM430-W210)
  fake.servos[2] = x_series(2079);
  std::uint8_t error = 0;

  std::uint16_t model = 0;
  REQUIRE(ph->ping(&fake, 1, &model, &error) == COMM_SUCCESS);
  CHECK(fake.packets.back() == hex("FF FF FD 00 01 03 00 01 19 4E"));
  CHECK(fake.replies.back() == hex("FF FF FD 00 01 07 00 55 00 06 04 26 65 5D"));
  CHECK(model == 1030);

  std::uint32_t position = 0;
  REQUIRE(ph->read4ByteTxRx(&fake, 1, 132, &position, &error) == COMM_SUCCESS);
  CHECK(fake.packets.back() == hex("FF FF FD 00 01 07 00 02 84 00 04 00 1D 15"));
  CHECK(fake.replies.back() == hex("FF FF FD 00 01 08 00 55 00 A6 00 00 00 8C C0"));
  CHECK(position == 166);

  REQUIRE(ph->write4ByteTxRx(&fake, 1, 116, 512, &error) == COMM_SUCCESS);
  CHECK(fake.packets.back() == hex("FF FF FD 00 01 09 00 03 74 00 00 02 00 00 CA 89"));
  CHECK(fake.replies.back() == hex("FF FF FD 00 01 04 00 55 00 A1 0C"));
  CHECK(fake.servos[1].get(116, 4) == 512);

  dynamixel::GroupSyncRead sync_read(&fake, ph, 132, 4);
  sync_read.addParam(1);
  sync_read.addParam(2);
  REQUIRE(sync_read.txRxPacket() == COMM_SUCCESS);
  CHECK(fake.packets.back() == hex("FF FF FD 00 FE 09 00 82 84 00 04 00 01 02 CE FA"));
  REQUIRE(fake.replies.size() >= 2);
  CHECK(fake.replies[fake.replies.size() - 2] ==
        hex("FF FF FD 00 01 08 00 55 00 A6 00 00 00 8C C0"));
  CHECK(fake.replies.back() == hex("FF FF FD 00 02 08 00 55 00 1F 08 00 00 BA BE"));
  CHECK(sync_read.getData(1, 132, 4) == 166);
  CHECK(sync_read.getData(2, 132, 4) == 2079);
}

TEST_CASE("DynamixelBus sync write matches the e-manual example") {
  const auto config = sim2servo::parse_config(R"(
name: two
bus: {type: dynamixel}
joints:
  - {name: a, id: 1, offset: 0, min: -1, max: 3}
  - {name: b, id: 2, offset: 0, min: -1, max: 3}
)");
  FakePort fake;
  fake.servos[1] = x_series(0);
  fake.servos[2] = x_series(0);
  sim2servo::DynamixelBus bus(config, fake);
  fake.packets.clear();

  const double rad_per_tick = 2.0 * sim2servo::kPi / 4096;
  bus.write({150 * rad_per_tick, 170 * rad_per_tick});
  REQUIRE(fake.packets.size() == 1);
  CHECK(fake.packets[0] ==
        hex("FF FF FD 00 FE 11 00 83 74 00 04 00 01 96 00 00 00 02 AA 00 00 00 82 87"));
  CHECK(fake.servos[1].get(116, 4) == 150);
  CHECK(fake.servos[2].get(116, 4) == 170);
}

TEST_CASE("DynamixelBus pings, reads the profile and enables torque without touching EEPROM") {
  const auto config = koch();
  FakePort fake = all_servos();
  fake.servos[2].set(108, 10, 4);   // profile acceleration
  fake.servos[2].set(112, 100, 4);  // profile velocity
  fake.servos[3].set(10, 4, 1);     // drive mode: time-based profile
  fake.servos[3].set(108, 200, 4);
  fake.servos[3].set(112, 800, 4);
  fake.servos[6].set(11, 5, 1);  // current-based position, as LeRobot sets the gripper
  sim2servo::DynamixelBus bus(config, fake);
  CHECK(bus.num_joints() == 6);
  for (std::uint8_t id = 1; id <= 6; ++id) CHECK(fake.servos[id].get(64, 1) == 1);
  for (const Bytes& p : fake.packets) {
    if (p[7] == 0x03) CHECK(p[8] == 64);  // the only register written is Torque Enable
  }

  const auto& profiles = bus.profiles();
  REQUIRE(profiles.size() == 6);
  CHECK(profiles[0].acceleration == 0);
  CHECK(profiles[1].acceleration == 10);
  CHECK(profiles[1].velocity == 100);
  CHECK(profiles[1].acceleration_rad_s2() == Approx(10 * 214.577 * 2 * sim2servo::kPi / 3600));
  CHECK(profiles[1].velocity_rad_s() == Approx(100 * kRadPerUnit));
  CHECK(profiles[2].time_based());
  CHECK(profiles[5].operating_mode == 5);
  CHECK_THAT(sim2servo::describe(profiles[1]),
             ContainsSubstring("id 2") && ContainsSubstring("velocity-based") &&
                 ContainsSubstring("acceleration 10 (3.745 rad/s^2)") &&
                 ContainsSubstring("velocity 100 (2.398 rad/s)"));
  CHECK_THAT(sim2servo::describe(profiles[2]), ContainsSubstring("time-based") &&
                                                   ContainsSubstring("acceleration time 200 ms") &&
                                                   ContainsSubstring("total time 800 ms"));
}

TEST_CASE("DynamixelBus switches every motor off when it is destroyed") {
  const auto config = koch();
  FakePort fake = all_servos();
  {
    sim2servo::DynamixelBus bus(config, fake);
  }
  for (std::uint8_t id = 1; id <= 6; ++id) CHECK(fake.servos[id].get(64, 1) == 0);
}

TEST_CASE("DynamixelBus names the servo that does not answer or is not in a position mode") {
  const auto config = koch();
  FakePort fake = all_servos();
  SECTION("missing servo") {
    fake.servos.erase(3);
    CHECK_THROWS_WITH(sim2servo::DynamixelBus(config, fake), ContainsSubstring("servo 3"));
  }
  SECTION("status error while connecting") {
    fake.status_error = 0x80;  // hardware error alert on every reply
    CHECK_THROWS_WITH(sim2servo::DynamixelBus(config, fake), ContainsSubstring("servo 1 reports"));
  }
  SECTION("velocity mode") {
    fake.servos[4].set(11, 1, 1);
    CHECK_THROWS_WITH(sim2servo::DynamixelBus(config, fake),
                      ContainsSubstring("servo 4: operating mode 1"));
  }
}

TEST_CASE("DynamixelBus reads velocities and positions in one sync read") {
  const auto config = koch();
  FakePort fake = all_servos();
  sim2servo::DynamixelBus bus(config, fake);
  fake.servos[4].set(132, 2048 + 1024, 4);  // a quarter turn from the offset
  fake.servos[4].set(128, static_cast<std::uint32_t>(-100), 4);
  fake.servos[1].set(132, static_cast<std::uint32_t>(-1024), 4);  // extended position below 0
  fake.packets.clear();

  sim2servo::Reading r;
  bus.read(r);
  REQUIRE(fake.packets.size() == 1);
  CHECK(fake.packets[0][7] == 0x82);
  CHECK(fake.packets[0][8] == 128);  // Present Velocity, then Present Position
  CHECK(fake.packets[0][10] == 8);
  CHECK(r.position[3] == Approx(sim2servo::kPi / 2));
  CHECK(r.velocity[3] == Approx(-100 * kRadPerUnit));
  CHECK(r.position[0] == Approx(-3072 * 2 * sim2servo::kPi / 4096));
  CHECK(r.position[5] == Approx(0.0));
  CHECK(r.velocity[5] == Approx(0.0));
}

TEST_CASE("DynamixelBus throws on a missing reply, a bad CRC or a hardware error") {
  const auto config = koch();
  FakePort fake = all_servos();
  sim2servo::DynamixelBus bus(config, fake);
  sim2servo::Reading r;
  SECTION("missing reply") {
    fake.servos.erase(5);
    CHECK_THROWS_WITH(bus.read(r), ContainsSubstring("servo 5"));
  }
  SECTION("bad CRC") {
    fake.corrupt_replies = true;
    CHECK_THROWS_WITH(bus.read(r), ContainsSubstring("servo 1"));
  }
  SECTION("hardware error alert") {
    fake.status_error = 0x80;
    CHECK_THROWS_WITH(bus.read(r), ContainsSubstring("servo 1 reports"));
  }
}

TEST_CASE("DynamixelBus writes all goals in one sync write, clamped to the encoder range") {
  const auto config = koch();
  FakePort fake = all_servos();
  sim2servo::DynamixelBus bus(config, fake);
  fake.packets.clear();

  bus.write({0.0, sim2servo::kPi / 2, -sim2servo::kPi / 2, 0.1, 0.0, 10.0});
  REQUIRE(fake.packets.size() == 1);
  CHECK(fake.packets[0][7] == 0x83);
  CHECK(fake.servos[1].get(116, 4) == 2048);
  CHECK(fake.servos[2].get(116, 4) == 3072);
  CHECK(fake.servos[3].get(116, 4) == 1024);
  CHECK(fake.servos[4].get(116, 4) == 2048 + 65);  // 0.1 rad = 65.19 ticks
  CHECK(fake.servos[6].get(116, 4) == 4095);
  CHECK_THROWS_AS(bus.write({0.0}), std::invalid_argument);
}
