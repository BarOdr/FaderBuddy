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
// limit), and a free-running unit, faster than its neighbours, failed every
// run. Under the raised bound it characterised at bd 113, k 93, vjump 1952
// (falling). 150 leaves room for quicker units still.
void test_a_fast_light_fader_is_plausible() {
  TEST_ASSERT_TRUE(motorcal_run_plausible(113, 93, 1952));
  TEST_ASSERT_TRUE(motorcal_run_plausible(113, 150, 1952));
}

// Above 150 the fit is taken as broken. A unit that quick would need more
// travel than a 60 mm fader gives for the two dwells, so the edge abort
// already stops it first; the bound guards against a glitched fit.
void test_a_slope_beyond_the_bound_is_rejected() {
  TEST_ASSERT_FALSE(motorcal_run_plausible(113, 151, 1952));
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
  RUN_TEST(test_a_slope_beyond_the_bound_is_rejected);
  RUN_TEST(test_the_other_bounds_still_reject);
  return UNITY_END();
}
