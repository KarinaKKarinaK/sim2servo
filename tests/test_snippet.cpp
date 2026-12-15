#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "sim2servo/mujoco_export.hpp"

using Catch::Matchers::ContainsSubstring;

TEST_CASE("history_samples covers the largest delay") {
  CHECK(sim2servo::history_samples(0.0, 0.002) == 0);
  CHECK(sim2servo::history_samples(0.03, 0.002) == 17);
  CHECK(sim2servo::history_samples(0.031, 0.002) == 18);
}

TEST_CASE("delay_snippet holds the delay, nsample and range") {
  sim2servo::DelayExport spec;
  spec.delay = 0.03;
  spec.range_min = 0.02;
  spec.range_max = 0.04;
  const std::string text = sim2servo::delay_snippet(spec, 0.002);
  CHECK_THAT(text, ContainsSubstring("delay=\"0.03\" nsample=\"22\""));
  CHECK_THAT(text,
             ContainsSubstring("<numeric name=\"sim2servo_delay_range\" data=\"0.02 0.04\"/>"));
}
