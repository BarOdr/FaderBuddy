// Host tests for the characterisation's plausibility bounds
// (motorcal_plausible.h). The cases are units measured in the field: a bound
// that rejects a healthy fader leaves it uncalibrated, and the product
// firmware refuses to drive an uncalibrated fader.

#include <unity.h>

#include "motorcal_plausible.h"

void setUp() {}
void tearDown() {}

// The reference unit (ABOUT_MOTOR_CONTROL.md, "The plant").
void test_the_reference_unit_is_plausible() {
  TEST_ASSERT_TRUE(motorcal_run_plausible(86, 29, 448));
}

// Entity's machine 24, 2026-12-02: passing units measured k up to 90 (the old
// limit) and a free-running unit, faster than its neighbours by about 15 %,
// failed every run. Its k lies above 90; a slope of 150 counts/s per duty is
// still a sound measurement of a quick, light fader.
void test_a_fast_light_fader_is_plausible() {
  TEST_ASSERT_TRUE(motorcal_run_plausible(60, 104, 1639));
  TEST_ASSERT_TRUE(motorcal_run_plausible(60, 150, 1639));
}

// Above the new limit the two-point fit is no longer believable: at 150 the
// dwell B speed already sits near the plant's 8000 counts/s ceiling.
void test_a_slope_beyond_the_plant_is_rejected() {
  TEST_ASSERT_FALSE(motorcal_run_plausible(60, 151, 1639));
}

void test_the_other_bounds_still_reject() {
  TEST_ASSERT_FALSE(motorcal_run_plausible(9, 29, 448));
  TEST_ASSERT_FALSE(motorcal_run_plausible(181, 29, 448));
  TEST_ASSERT_FALSE(motorcal_run_plausible(86, 7, 448));
  TEST_ASSERT_FALSE(motorcal_run_plausible(86, 29, 99));
  TEST_ASSERT_FALSE(motorcal_run_plausible(86, 29, 4001));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_the_reference_unit_is_plausible);
  RUN_TEST(test_a_fast_light_fader_is_plausible);
  RUN_TEST(test_a_slope_beyond_the_plant_is_rejected);
  RUN_TEST(test_the_other_bounds_still_reject);
  return UNITY_END();
}
