// Host tests of the ticks (HAPTIC_TICKS, firmware/src/haptic_tick.h): when a
// move under the hand crosses a tick, the pulse it gives, and the validation of
// the config word.
//
//   pio test -e native_test

#include <unity.h>

#include "haptic_notch.h"
#include "haptic_tick.h"

static const uint8_t H = HAPTIC_TICK_HYSTERESIS;

static uint16_t ticks_config(uint8_t count, uint8_t strength) {
  return (uint16_t)((HAPTIC_TICKS << HAPTIC_MODE_bp) | (count << HAPTIC_DETENT_COUNT_bp) |
                    (strength << HAPTIC_DETENT_STRENGTH_bp));
}

static bool crossed(uint8_t prev, uint8_t now, const uint8_t *ticks, uint8_t count) {
  return haptic_tick_crossed(prev, now, ticks, count, H);
}

void setUp() {}
void tearDown() {}

void test_mode_is_six_and_fits_the_mode_field() {
  TEST_ASSERT_EQUAL_UINT8(6, HAPTIC_TICKS);
  TEST_ASSERT_EQUAL_UINT16(HAPTIC_TICKS, ticks_config(4, 7) & HAPTIC_MODE_bm);
}

void test_firmware_version_is_1_13_and_implements_ticks() {
  TEST_ASSERT_EQUAL_HEX16(0x010D, FW_VERSION_HAPTIC_TICKS);
  TEST_ASSERT_TRUE(FW_VERSION >= FW_VERSION_HAPTIC_TICKS);
}

void test_valid_with_one_to_four_ticks_and_no_width() {
  TEST_ASSERT_TRUE(haptic_config_valid(ticks_config(1, 0)));
  TEST_ASSERT_TRUE(haptic_config_valid(ticks_config(4, 7)));
  TEST_ASSERT_TRUE(haptic_config_valid(ticks_config(2, 3)));
}

void test_rejects_no_tick_and_more_than_four() {
  TEST_ASSERT_FALSE(haptic_config_valid(ticks_config(0, 3)));
  TEST_ASSERT_FALSE(haptic_config_valid(ticks_config(5, 3)));
  TEST_ASSERT_FALSE(haptic_config_valid(ticks_config(15, 3)));
}

void test_moving_up_across_a_tick_fires_once_past_the_margin() {
  const uint8_t ticks[] = {100};
  TEST_ASSERT_FALSE(crossed(90, 100, ticks, 1));
  TEST_ASSERT_FALSE(crossed(90, 100 + H - 1, ticks, 1));
  TEST_ASSERT_TRUE(crossed(90, 100 + H, ticks, 1));
  TEST_ASSERT_TRUE(crossed(99, 200, ticks, 1));
}

void test_moving_down_across_a_tick_fires_past_the_margin() {
  const uint8_t ticks[] = {100};
  TEST_ASSERT_FALSE(crossed(110, 100 - H + 1, ticks, 1));
  TEST_ASSERT_TRUE(crossed(110, 100 - H, ticks, 1));
  TEST_ASSERT_TRUE(crossed(101, 0, ticks, 1));
}

void test_a_hand_resting_on_a_tick_feels_it_once() {
  // After a pulse the caller moves prev to where the fader was: wobbling
  // within the margin on the far side, and back to the tick, fires nothing
  const uint8_t ticks[] = {100};
  uint8_t prev = 100 + H;
  TEST_ASSERT_FALSE(crossed(prev, 100, ticks, 1));
  TEST_ASSERT_FALSE(crossed(prev, 100 - H + 1, ticks, 1));
  TEST_ASSERT_FALSE(crossed(prev, 100 + 1, ticks, 1));
}

void test_leaving_a_tick_the_hand_started_on_is_no_crossing() {
  const uint8_t ticks[] = {100};
  TEST_ASSERT_FALSE(crossed(100, 150, ticks, 1));
  TEST_ASSERT_FALSE(crossed(100, 50, ticks, 1));
}

void test_a_move_that_stays_on_one_side_fires_nothing() {
  const uint8_t ticks[] = {100, 200};
  TEST_ASSERT_FALSE(crossed(10, 99, ticks, 2));
  TEST_ASSERT_FALSE(crossed(150, 110, ticks, 2));
  TEST_ASSERT_FALSE(crossed(250, 210, ticks, 2));
}

void test_any_of_the_first_count_ticks_counts_in_any_order() {
  const uint8_t ticks[] = {200, 40, 120, 80};
  TEST_ASSERT_TRUE(crossed(30, 50, ticks, 4));
  TEST_ASSERT_TRUE(crossed(130, 110, ticks, 4));
  TEST_ASSERT_TRUE(crossed(190, 210, ticks, 4));
}

void test_positions_past_count_are_ignored() {
  const uint8_t ticks[] = {200, 40, 120, 80};
  TEST_ASSERT_FALSE(crossed(30, 50, ticks, 1));
  TEST_ASSERT_FALSE(crossed(70, 90, ticks, 3));
  TEST_ASSERT_TRUE(crossed(70, 90, ticks, 4));
}

void test_ticks_near_the_ends_can_still_be_crossed() {
  const uint8_t top[] = {254};
  TEST_ASSERT_TRUE(crossed(200, 255, top, 1));
  const uint8_t bottom[] = {1};
  TEST_ASSERT_TRUE(crossed(50, 0, bottom, 1));
}

void test_pulse_pushes_against_the_motion() {
  TEST_ASSERT_EQUAL_INT16(-150, haptic_tick_pulse(90, 110, 150));
  TEST_ASSERT_EQUAL_INT16(150, haptic_tick_pulse(110, 90, 150));
}

void test_pulse_drives_for_its_length_then_coasts() {
  TEST_ASSERT_EQUAL_INT16(-150, haptic_tick_drive(0, -150));
  TEST_ASSERT_EQUAL_INT16(-150, haptic_tick_drive(HAPTIC_TICK_PULSE_MS - 1, -150));
  TEST_ASSERT_EQUAL_INT16(0, haptic_tick_drive(HAPTIC_TICK_PULSE_MS, -150));
  TEST_ASSERT_EQUAL_INT16(0, haptic_tick_drive(200, 150));
  TEST_ASSERT_EQUAL_INT16(150, haptic_tick_drive(3, 150));
}

void test_no_pulse_drives_nothing() {
  TEST_ASSERT_EQUAL_INT16(0, haptic_tick_drive(0, 0));
}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_mode_is_six_and_fits_the_mode_field);
  RUN_TEST(test_firmware_version_is_1_13_and_implements_ticks);
  RUN_TEST(test_valid_with_one_to_four_ticks_and_no_width);
  RUN_TEST(test_rejects_no_tick_and_more_than_four);
  RUN_TEST(test_moving_up_across_a_tick_fires_once_past_the_margin);
  RUN_TEST(test_moving_down_across_a_tick_fires_past_the_margin);
  RUN_TEST(test_a_hand_resting_on_a_tick_feels_it_once);
  RUN_TEST(test_leaving_a_tick_the_hand_started_on_is_no_crossing);
  RUN_TEST(test_a_move_that_stays_on_one_side_fires_nothing);
  RUN_TEST(test_any_of_the_first_count_ticks_counts_in_any_order);
  RUN_TEST(test_positions_past_count_are_ignored);
  RUN_TEST(test_ticks_near_the_ends_can_still_be_crossed);
  RUN_TEST(test_pulse_pushes_against_the_motion);
  RUN_TEST(test_pulse_drives_for_its_length_then_coasts);
  RUN_TEST(test_no_pulse_drives_nothing);
  return UNITY_END();
}
