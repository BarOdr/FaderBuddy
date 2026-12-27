// Host tests for what the characterisation derives from the Stribeck jump
// (motorcal_derive.h): the velocity floor, and the window in which a move
// counts as arrived.

#include <unity.h>

#include "motorcal_derive.h"
#include "shared/i2c_data.h"

void setUp() {}
void tearDown() {}

// 255 position counts over the shortest travel a calibration accepts, 900 ADC
// counts: 2 position counts are 7 ADC counts there and 8 on a full 1023.
#define WINDOW (8)

static uint16_t window_for(uint16_t vjump) { return motorcal_deadband(motorcal_vel_min(vjump)); }

// The reference unit (ABOUT_MOTOR_CONTROL.md, "The plant") always had 8.
void test_the_reference_unit_keeps_its_window() {
  TEST_ASSERT_EQUAL_UINT16(560, motorcal_vel_min(448));
  TEST_ASSERT_EQUAL_UINT16(WINDOW, window_for(448));
}

// Entity's machine 24, 2026-12-02: a quick unit's jump, whose window was 20
// (5 of the 255 position counts), so its moves could end that far off.
void test_a_quick_unit_arrives_as_close_as_the_reference_unit() {
  TEST_ASSERT_EQUAL_UINT16(WINDOW, window_for(1952));
}

void test_every_plausible_jump_gives_the_same_window() {
  for (uint16_t vjump = 100; vjump <= 4000; vjump++) {
    TEST_ASSERT_EQUAL_UINT16(WINDOW, window_for(vjump));
  }
}

// Only the window changed: the slowest speed asked for still follows the
// unit, between the same bounds.
void test_the_velocity_floor_still_follows_the_unit() {
  TEST_ASSERT_EQUAL_UINT16(200, motorcal_vel_min(100));
  TEST_ASSERT_EQUAL_UINT16(1000, motorcal_vel_min(800));
  TEST_ASSERT_EQUAL_UINT16(1500, motorcal_vel_min(1952));
  TEST_ASSERT_EQUAL_UINT16(1500, motorcal_vel_min(4000));
}

// A board with this window is told apart from a 1.13 by its version.
void test_the_firmware_has_a_version_of_its_own() {
  TEST_ASSERT_TRUE(FW_VERSION > FW_VERSION_HAPTIC_TICKS);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_the_reference_unit_keeps_its_window);
  RUN_TEST(test_a_quick_unit_arrives_as_close_as_the_reference_unit);
  RUN_TEST(test_every_plausible_jump_gives_the_same_window);
  RUN_TEST(test_the_velocity_floor_still_follows_the_unit);
  RUN_TEST(test_the_firmware_has_a_version_of_its_own);
  return UNITY_END();
}
