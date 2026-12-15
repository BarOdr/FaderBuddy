// Host tests of the ticks' state machine (HAPTIC_TICKS, haptic_tick_step() in
// firmware/src/haptic_tick.h), as the firmware steps it once per control tick:
// arming, the pulse timed in milliseconds, the refractory window that keeps a
// pulse from firing itself again, the hand leaving, disarming, and ticks at the
// ends of the travel.
//
//   pio test -e native_test

#include <unity.h>

#include "haptic_notch.h"
#include "haptic_tick.h"

static const int16_t L = 150;  // the strength's drive, below the tick cap
static const uint8_t H = HAPTIC_TICK_HYSTERESIS;

static uint8_t positions[HAPTIC_PLACED_NOTCHES_MAX];
static uint8_t count;

static void ticks_at(uint8_t a) {
  positions[0] = a;
  count = 1;
}

// One control tick as motor_update() runs it: the nearest tick searched, then
// the step
static int16_t step(HapticTick &t, bool on, uint8_t here, uint16_t now) {
  return haptic_tick_step(t, on, here, haptic_placed_notch_nearest(positions, count, here), L, now);
}

// A hand on the fader at `here`, armed at `now`
static HapticTick armed_at(uint8_t here, uint16_t now) {
  HapticTick t = {};
  step(t, true, here, now);
  return t;
}

void setUp() { count = 0; }
void tearDown() {}

void test_the_first_step_under_a_hand_arms_and_fires_nothing() {
  ticks_at(100);
  HapticTick t = {};
  // Taken already past the tick: the step anchors there, no crossing
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 100 + H + 5, 0));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 100 + H + 6, 1));
  // Then a move back across fires, against the motion (up)
  TEST_ASSERT_EQUAL_INT16(L, step(t, true, 100 - H, 2));
}

void test_a_crossing_fires_against_the_motion() {
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 100 + H - 1, 1));
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 100 + H, 2));
}

void test_the_pulse_lasts_its_length_in_milliseconds_not_steps() {
  ticks_at(100);
  HapticTick t = armed_at(90, 1000);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 104, 1000));
  // Called only twice in the pulse: it still drives until its length is up...
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 104, 1000 + HAPTIC_TICK_PULSE_MS - 1));
  // ...and not one millisecond longer
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 104, 1000 + HAPTIC_TICK_PULSE_MS));
}

void test_a_stalled_loop_does_not_lengthen_the_pulse() {
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 104, 5));
  // The next pass comes 30 ms late: the pulse is long over
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 104, 35));
}

void test_the_pulse_pushing_the_fader_back_across_fires_no_second_pulse() {
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 10));
  // The pulse pushes the cap back under a light touch, across the tick: the
  // pulse goes on as it was, nothing fires the other way
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 97, 13));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 96, 10 + HAPTIC_TICK_PULSE_MS));
  // Just after the pulse the hand takes it back across: nothing either
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 104, 30));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 96, 40));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 105, 10 + HAPTIC_TICK_REFRACTORY_MS - 1));
  // Resting past the tick after the window: still nothing
  for (uint16_t ms = 10 + HAPTIC_TICK_REFRACTORY_MS; ms < 400; ms++) TEST_ASSERT_EQUAL_INT16(0, step(t, true, 105, ms));
}

void test_a_real_move_back_after_the_window_fires_again() {
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 10));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 110, 10 + HAPTIC_TICK_REFRACTORY_MS));
  TEST_ASSERT_EQUAL_INT16(L, step(t, true, 100 - H, 300));
}

void test_the_refractory_window_covers_the_pulse_and_a_settle() {
  TEST_ASSERT_TRUE(HAPTIC_TICK_REFRACTORY_MS >= 40);
  TEST_ASSERT_TRUE(HAPTIC_TICK_REFRACTORY_MS <= 60);
  TEST_ASSERT_TRUE(HAPTIC_TICK_REFRACTORY_MS > HAPTIC_TICK_PULSE_MS);
}

void test_the_hand_leaving_mid_pulse_stops_the_drive_at_once() {
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 104, 1));
  TEST_ASSERT_EQUAL_INT16(0, step(t, false, 104, 2));
  // Back under the hand within the pulse's length: the old pulse is gone
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 104, 3));
}

void test_a_touch_blocked_by_an_injection_never_pulses() {
  // `on` is false for a hand whose haptics an injection blocks
  // (touch_haptics_allowed() false): crossings in both directions, nothing
  ticks_at(100);
  HapticTick t = {};
  uint16_t ms = 0;
  for (uint8_t round = 0; round < 3; round++) {
    for (uint8_t p = 80; p < 120; p++) TEST_ASSERT_EQUAL_INT16(0, step(t, false, p, ms++));
    for (uint8_t p = 120; p > 80; p--) TEST_ASSERT_EQUAL_INT16(0, step(t, false, p, ms++));
  }
}

void test_a_long_hold_never_starts_the_pulse_again() {
  // 70 s past a tick at 2 steps per ms: no counter or clock wrap restarts it
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 104, 1));
  uint16_t now = 1;
  for (uint32_t i = 0; i < 140000UL; i++) {
    if (i & 1) now++;
    if ((uint16_t)(now - 1) >= HAPTIC_TICK_PULSE_MS) TEST_ASSERT_EQUAL_INT16(0, step(t, true, 104, now));
    else step(t, true, 104, now);
  }
}

void test_disarm_reanchors_where_the_fader_is() {
  // set_mode() and a config write: the next step anchors and fires nothing,
  // even across a tick from the old anchor
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  haptic_tick_disarm(t);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 104, 1));
  TEST_ASSERT_EQUAL_INT16(L, step(t, true, 100 - H, 2));
}

void test_a_tick_moved_under_a_held_fader_fires_nothing() {
  // The hand took the fader at 90 and moved it to 97, no tick in between. The
  // brain then moves the tick to 93 (REG_LAYER_NOTCHES): with no hand movement
  // nothing may fire
  positions[0] = 120;
  count = 1;
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 97, 1));
  haptic_tick_position_write(t, &positions[0], 93);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 97, 2));
  // A real crossing of the new position still fires
  TEST_ASSERT_EQUAL_INT16(L, step(t, true, 93 - H, 3));
}

void test_a_tick_at_the_bottom_end_never_fires() {
  // The end stop already tells the hand; a pulse there would push the fader
  // off the end it was taken to
  ticks_at(0);
  HapticTick t = armed_at(50, 0);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 0, 1));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 40, 200));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 0, 400));
}

void test_a_tick_at_the_top_end_never_fires() {
  ticks_at(255);
  HapticTick t = armed_at(200, 0);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 255, 1));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 210, 200));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 255, 400));
}

void test_ticks_inside_the_travel_fire_alongside_an_end_tick() {
  positions[0] = 255;
  positions[1] = 128;
  count = 2;
  HapticTick t = armed_at(100, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 128 + H, 1));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 255, 300));
  TEST_ASSERT_EQUAL_INT16(L, step(t, true, 128 - H, 600));
}

void test_the_tick_drive_is_capped_below_the_strongest_strength() {
  TEST_ASSERT_TRUE(HAPTIC_TICK_MAX_DRIVE < 254);
  TEST_ASSERT_TRUE(HAPTIC_TICK_MAX_DRIVE >= L);
  ticks_at(100);
  HapticTick t = {};
  haptic_tick_step(t, true, 90, 100, 254, 0);
  TEST_ASSERT_EQUAL_INT16(-HAPTIC_TICK_MAX_DRIVE, haptic_tick_step(t, true, 104, 100, 254, 1));
}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_the_first_step_under_a_hand_arms_and_fires_nothing);
  RUN_TEST(test_a_crossing_fires_against_the_motion);
  RUN_TEST(test_the_pulse_lasts_its_length_in_milliseconds_not_steps);
  RUN_TEST(test_a_stalled_loop_does_not_lengthen_the_pulse);
  RUN_TEST(test_the_pulse_pushing_the_fader_back_across_fires_no_second_pulse);
  RUN_TEST(test_a_real_move_back_after_the_window_fires_again);
  RUN_TEST(test_the_refractory_window_covers_the_pulse_and_a_settle);
  RUN_TEST(test_the_hand_leaving_mid_pulse_stops_the_drive_at_once);
  RUN_TEST(test_a_touch_blocked_by_an_injection_never_pulses);
  RUN_TEST(test_a_long_hold_never_starts_the_pulse_again);
  RUN_TEST(test_disarm_reanchors_where_the_fader_is);
  RUN_TEST(test_a_tick_moved_under_a_held_fader_fires_nothing);
  RUN_TEST(test_a_tick_at_the_bottom_end_never_fires);
  RUN_TEST(test_a_tick_at_the_top_end_never_fires);
  RUN_TEST(test_ticks_inside_the_travel_fire_alongside_an_end_tick);
  RUN_TEST(test_the_tick_drive_is_capped_below_the_strongest_strength);
  return UNITY_END();
}
