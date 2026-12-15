#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "sim2servo/units.hpp"

using sim2servo::JointConfig;
using sim2servo::kPi;

TEST_CASE("ticks and radians convert with offset and sign") {
  JointConfig j;
  j.offset = 2048;
  CHECK(sim2servo::ticks_to_rad(2048, j, 4096) == 0.0);
  CHECK(sim2servo::ticks_to_rad(3072, j, 4096) == Catch::Approx(kPi / 2));
  j.sign = -1;
  CHECK(sim2servo::ticks_to_rad(3072, j, 4096) == Catch::Approx(-kPi / 2));
  CHECK(sim2servo::rad_to_ticks(-kPi / 2, j, 4096) == 3072);
}

TEST_CASE("rad_to_ticks rounds and clamps to the encoder range") {
  JointConfig j;
  for (int ticks : {0, 1, 1000, 2048, 4095}) {
    CHECK(sim2servo::rad_to_ticks(sim2servo::ticks_to_rad(ticks, j, 4096), j, 4096) == ticks);
  }
  CHECK(sim2servo::rad_to_ticks(10.0, j, 4096) == 4095);
  CHECK(sim2servo::rad_to_ticks(-10.0, j, 4096) == 0);
}
