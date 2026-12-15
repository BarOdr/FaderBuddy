// Host tests of the ticks' state machine (HAPTIC_TICKS, haptic_tick_step() in
// firmware/src/haptic_tick.h), as the firmware steps it once per control tick:
// arming, the pulse timed in milliseconds, the window that keeps a pulse from
// firing itself again, what was told, the hand leaving, disarming, ticks at
// the ends of the travel, and scripted sweeps of the invariants I1-I4 written
// at the top of haptic_tick.h.
//
//   pio test -e native_test

#include <stdio.h>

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

void test_the_window_outlasts_the_pulse_then_ends() {
  // Behaviour, not the constants (they will be tuned on machine 24): right
  // after the pulse's last millisecond a crossing is still quiet; when the
  // window is over a crossing fires again
  positions[0] = 100;
  positions[1] = 130;
  count = 2;
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 10));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 133, 10 + HAPTIC_TICK_PULSE_MS));
  TEST_ASSERT_EQUAL_INT16(L, step(t, true, 127, 10 + HAPTIC_TICK_REFRACTORY_MS));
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

void test_a_light_finger_pushed_back_by_the_pulse_feels_one_tick_not_a_wall() {
  // Gate 2 finding 1 (I1): a light finger pushes up across the tick, the
  // pulse throws the cap back across it, and the finger brings it up again
  // after the window. That is the same crossing, already told: nothing, however
  // often the cap comes back
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 10));
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 97, 13));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 97, 10 + HAPTIC_TICK_PULSE_MS));
  uint16_t ms = 10 + HAPTIC_TICK_REFRACTORY_MS + 10;
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 103, ms));
  // Not thrown back this time (nothing fired); the finger goes on up
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 110, ms + 100));
}

void test_a_real_move_back_across_after_a_throw_back_still_ticks() {
  // What was told is one crossing, not the tick for good: the hand really
  // going back down across it, and up again, feels both
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 10));
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 97, 13));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 103, 200));  // the same crossing again
  TEST_ASSERT_EQUAL_INT16(L, step(t, true, 97, 400));   // the hand goes back down
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 600)); // and up
}

void test_a_mode_change_forgets_what_was_told() {
  // set_mode(): the fader may have been moved by a remote move, or was let go
  // for the idle time. The hand's next crossing is a new one
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 10));
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 97, 13));
  haptic_tick_reset(t);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 97, 500));
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 501));
}

void test_a_touch_dropout_in_the_window_does_not_fire_the_coast_back() {
  // Gate 2 finding 2 (I2): the touch reads off for one pass while the pulse
  // pushes the cap back. The window is still on after it: the cap coasting
  // back across the tick fires nothing the other way
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 10));
  TEST_ASSERT_EQUAL_INT16(0, step(t, false, 101, 12));  // I3
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 101, 12));   // the pulse does not come back
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 97, 14));
  // and the hand taking it up again after the window: told already (I1)
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 103, 10 + HAPTIC_TICK_REFRACTORY_MS + 10));
}

void test_a_config_write_in_the_window_does_not_fire_the_coast_back() {
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 10));
  haptic_tick_disarm(t);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 101, 12));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 97, 14));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 103, 10 + HAPTIC_TICK_REFRACTORY_MS + 10));
}

void test_a_position_write_in_the_window_does_not_fire_the_coast_back() {
  ticks_at(100);
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 10));
  haptic_tick_position_write(t, &positions[0], 100);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 101, 12));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 97, 14));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 103, 10 + HAPTIC_TICK_REFRACTORY_MS + 10));
}

void test_the_window_ends_on_time_after_a_dropout() {
  // The window kept across a dropout is the same window, not a new one
  positions[0] = 100;
  positions[1] = 130;
  count = 2;
  HapticTick t = armed_at(90, 0);
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 103, 10));
  TEST_ASSERT_EQUAL_INT16(0, step(t, false, 103, 12));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 103, 13));
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 133, 10 + HAPTIC_TICK_REFRACTORY_MS));
}

void test_a_fader_taken_exactly_on_a_tick_still_feels_it_later() {
  // Gate 2 finding 3: on the tick the hand is on neither side. Once it is the
  // hysteresis clear of it, that is its side, and coming back across fires
  ticks_at(100);
  HapticTick t = armed_at(100, 0);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 100 + H - 1, 100));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 100 + H, 200));
  TEST_ASSERT_EQUAL_INT16(L, step(t, true, 100 - H, 300));
}

void test_leaving_a_tick_the_fader_was_taken_on_fires_nothing() {
  // Either way; the wobble of a hand resting on it neither
  ticks_at(100);
  HapticTick t = armed_at(100, 0);
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 101, 100));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 98, 200));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 100 - H, 300));
  TEST_ASSERT_EQUAL_INT16(0, step(t, true, 80, 400));
  // and from there up across it: a crossing
  TEST_ASSERT_EQUAL_INT16(-L, step(t, true, 100 + H, 500));
}

// ---------------------------------------------------------------------------
// Scripted sweeps: the invariants I1-I4 of haptic_tick.h under a simple model
// of the cap. The hand takes the fader at 80, moves it up to 120, rests, and
// moves it down to 80, one count every `hand_passes` control passes (2 per
// ms). A pulse throws the cap `throw_counts` (0-10) the pulse's way: half
// while it drives, half as the cap coasts on for twice the pulse's length
// after the drive stops (also when a dropout cut the pulse short). The hand
// then takes the cap back to where it holds it, one count
// every `recover_passes`. One event may come at any pass: a touch dropout, a
// config write, a tick position write, or a stalled loop. A stall is real
// time: for its length the step is not called, the hand and the cap move on,
// and the motor keeps the drive of the last pass, as the PWM does.

enum SweepEvent : uint8_t { EV_NONE, EV_DROPOUT, EV_CONFIG_WRITE, EV_POSITION_WRITE, EV_STALL, EV_COUNT };

struct Sweep {
  uint8_t throw_counts;     // how far a whole pulse throws the cap
  uint8_t recover_passes;   // passes per count the hand regains
  uint8_t hand_passes;      // passes per count of the hand's move
  SweepEvent event;
  uint16_t event_pass;      // the pass the event comes at
  uint8_t event_length;     // a dropout's passes, a stall's milliseconds
  uint16_t event_every;     // 0: once; else again every so many passes
};

struct SweepResult {
  uint8_t pulses_up;    // pulses begun while the hand moved up (or rested after)
  uint8_t pulses_down;  // pulses begun while the hand moved down
  char failed[96];      // the first invariant broken, "" for none
};

static const uint16_t PULSE_PASSES = HAPTIC_TICK_PULSE_MS * 2;

static bool sweep_event_now(const Sweep &s, uint16_t pass, uint8_t length) {
  if (s.event == EV_NONE || pass < s.event_pass) return false;
  uint16_t since = pass - s.event_pass;
  if (s.event_every) since %= s.event_every;
  return since < length;
}

static SweepResult sweep_run(const Sweep &s) {
  SweepResult r = {};
  HapticTick t = {};
  int16_t hand = 80;
  int8_t dir = 1;           // the hand's direction, kept while it rests
  int32_t thrown = 0;       // the cap's displacement by pulses, in 1/4096 count
  int32_t speed = 0;        // its speed from the last pulse, 1/4096 count per pass
  uint16_t ms = 1000;       // millis()
  bool pulsing = false;
  int16_t drive = 0;        // what the motor has: the last pass's output
  uint16_t pulse_start = 0;
  uint16_t rest = 0;
  const uint16_t REST_PASSES = 200;  // at the top, counted once the hand has the cap back
  uint16_t tail = 300;               // passes after the hand is back at 80

  for (uint16_t pass = 0; tail > 0 && pass < 20000; pass++) {
    if (dir < 0 && hand == 80) tail--;
    if (pass & 1) ms++;

    // The hand's script
    if (pass % s.hand_passes == 0) {
      if (dir > 0 && hand < 120) hand++;
      else if (dir > 0 && (rest < REST_PASSES || thrown != 0)) rest += thrown == 0 ? s.hand_passes : 0;
      else if (hand > 80) {
        dir = -1;
        hand--;
      }
    }
    // The hand takes the thrown cap back
    if (drive == 0 && speed == 0 && thrown != 0 && pass % s.recover_passes == 0) {
      thrown = (thrown > -4096 && thrown < 4096) ? 0 : thrown + (thrown > 0 ? -4096 : 4096);
    }
    int16_t cap = hand + (int16_t)(thrown / 4096);
    if (cap < 0) cap = 0;
    if (cap > 255) cap = 255;

    if (!(s.event == EV_STALL && sweep_event_now(s, pass, 2 * s.event_length))) {
      bool on = !(s.event == EV_DROPOUT && sweep_event_now(s, pass, s.event_length));
      if (s.event == EV_CONFIG_WRITE && sweep_event_now(s, pass, 1)) haptic_tick_disarm(t);
      if (s.event == EV_POSITION_WRITE && sweep_event_now(s, pass, 1))
        haptic_tick_position_write(t, &positions[0], positions[0]);

      drive = step(t, on, (uint8_t)cap, ms);

      // I3: no drive on a pass without the hand
      if (!on && drive != 0 && !r.failed[0])
        snprintf(r.failed, sizeof r.failed, "I3: drive %d with the hand off, pass %u", drive, pass);
      if (drive != 0) {
        if (!pulsing) {
          pulsing = true;
          pulse_start = ms;
          if (dir > 0) r.pulses_up++;
          else r.pulses_down++;
          // I2: against the hand's motion, never with it
          if ((drive > 0) != (dir < 0) && !r.failed[0])
            snprintf(r.failed, sizeof r.failed, "I2: pulse %d with the hand moving %d, pass %u", drive, dir, pass);
        }
        // I4: a pulse lasts at most its time budget, as the passes see it
        if ((uint16_t)(ms - pulse_start) >= HAPTIC_TICK_PULSE_MS && !r.failed[0])
          snprintf(r.failed, sizeof r.failed, "I4: drive %u ms into a pulse, pass %u", (unsigned)(ms - pulse_start), pass);
      } else {
        pulsing = false;
      }
    }
    // The model: the motor drives the cap its way...
    int32_t full = (int32_t)s.throw_counts * 4096 / (2 * PULSE_PASSES);
    if (drive != 0) {
      speed = drive > 0 ? full : -full;
    } else {
      // ...and the cap coasts on, slowing to a stop over twice the pulse's length
      int32_t slowing = full / (2 * PULSE_PASSES);
      if (speed > slowing) speed -= slowing;
      else if (speed < -slowing) speed += slowing;
      else speed = 0;
    }
    thrown += speed;
  }
  // I1: one hand crossing of a tick, at most one pulse (each tick is crossed
  // once up and once down)
  if ((r.pulses_up > count || r.pulses_down > count) && !r.failed[0])
    snprintf(r.failed, sizeof r.failed, "I1: %u pulses up, %u down for %u ticks", r.pulses_up, r.pulses_down, count);
  return r;
}

static const uint8_t SWEEP_RECOVER[] = {1, 40, 120};  // 120: back across the tick long after the window
static const uint8_t SWEEP_HAND[] = {2, 8, 40};

static void sweep_check(const Sweep &s) {
  SweepResult r = sweep_run(s);
  if (!r.failed[0]) return;
  char message[224];
  snprintf(message, sizeof message, "%s [ticks %u, throw %u, recover %u, hand %u, event %u at pass %u length %u every %u]",
           r.failed, count, s.throw_counts, s.recover_passes, s.hand_passes, s.event, s.event_pass, s.event_length,
           s.event_every);
  TEST_FAIL_MESSAGE(message);
}

// One tick, or two as close as a full throw allows without one pulse carrying
// the cap back across the other
static void sweep_ticks(uint8_t how_many) {
  positions[0] = 100;
  positions[1] = 116;
  count = how_many;
}

void test_sweep_whatever_the_pulse_does_to_the_cap_the_invariants_hold() {
  for (uint8_t how_many = 1; how_many <= 2; how_many++) {
    sweep_ticks(how_many);
    for (uint8_t thrown = 0; thrown <= 10; thrown++) {
      for (uint8_t rec = 0; rec < sizeof SWEEP_RECOVER; rec++) {
        for (uint8_t spd = 0; spd < sizeof SWEEP_HAND; spd++) {
          Sweep s = {thrown, SWEEP_RECOVER[rec], SWEEP_HAND[spd], EV_NONE, 0, 0, 0};
          sweep_check(s);
          // Alive: with a hand slower than the window every tick is told once
          // each way, whatever the throw
          if (s.hand_passes < 8) continue;
          SweepResult r = sweep_run(s);
          char m[96];
          snprintf(m, sizeof m, "throw %u, recover %u, hand %u: %u up, %u down", thrown, s.recover_passes, s.hand_passes, r.pulses_up, r.pulses_down);
          TEST_ASSERT_EQUAL_MESSAGE(count, r.pulses_up, m);
          TEST_ASSERT_EQUAL_MESSAGE(count, r.pulses_down, m);
        }
      }
    }
  }
}

void test_sweep_dropouts_writes_and_stalls_at_any_pass_keep_the_invariants() {
  static const uint8_t LENGTHS[] = {1, 3, 30};  // a dropout's passes, a stall's milliseconds
  static const uint16_t EVERY[] = {7, 37, 211};
  for (uint8_t how_many = 1; how_many <= 2; how_many++) {
    sweep_ticks(how_many);
    for (uint8_t thrown = 0; thrown <= 10; thrown++) {
      for (uint8_t rec = 0; rec < sizeof SWEEP_RECOVER; rec++) {
        for (uint8_t spd = 0; spd < sizeof SWEEP_HAND; spd++) {
          for (uint8_t ev = EV_DROPOUT; ev < EV_COUNT; ev++) {
            bool has_length = ev == EV_DROPOUT || ev == EV_STALL;
            for (uint8_t len = 0; len < (has_length ? sizeof LENGTHS : 1); len++) {
              Sweep s = {thrown, SWEEP_RECOVER[rec], SWEEP_HAND[spd], (SweepEvent)ev, 0, LENGTHS[len], 0};
              // A stall that holds the drive for 30 ms throws the cap far
              // past the model's 10 counts, across the second tick: outside
              // what the rule promises for ticks this close (haptic_tick.h)
              if (ev == EV_STALL && how_many == 2 && LENGTHS[len] > 3) continue;
              // Once, at every pass from just before the first tick's pulse
              // to well after its window (the hand is at tick + hysteresis
              // at pass 23 * hand_passes)
              uint16_t fire = 23 * s.hand_passes;
              if (how_many == 1) {
                for (s.event_pass = fire - 8;
                     s.event_pass < fire + 2 * PULSE_PASSES + 2 * HAPTIC_TICK_REFRACTORY_MS + 40; s.event_pass++)
                  sweep_check(s);
              }
              // Again and again, at every phase
              for (uint8_t rep = 0; rep < sizeof EVERY / sizeof EVERY[0]; rep++) {
                // (a stall leaves passes between its repeats)
                if (ev == EV_STALL && EVERY[rep] < 4 * 2 * LENGTHS[len]) continue;
                s.event_every = EVERY[rep];
                for (s.event_pass = 0; s.event_pass < EVERY[rep]; s.event_pass++) sweep_check(s);
              }
              s.event_every = 0;
            }
          }
        }
      }
    }
  }
}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_the_first_step_under_a_hand_arms_and_fires_nothing);
  RUN_TEST(test_a_crossing_fires_against_the_motion);
  RUN_TEST(test_the_pulse_lasts_its_length_in_milliseconds_not_steps);
  RUN_TEST(test_a_stalled_loop_does_not_lengthen_the_pulse);
  RUN_TEST(test_the_pulse_pushing_the_fader_back_across_fires_no_second_pulse);
  RUN_TEST(test_a_real_move_back_after_the_window_fires_again);
  RUN_TEST(test_the_window_outlasts_the_pulse_then_ends);
  RUN_TEST(test_the_hand_leaving_mid_pulse_stops_the_drive_at_once);
  RUN_TEST(test_a_touch_blocked_by_an_injection_never_pulses);
  RUN_TEST(test_a_long_hold_never_starts_the_pulse_again);
  RUN_TEST(test_disarm_reanchors_where_the_fader_is);
  RUN_TEST(test_a_tick_moved_under_a_held_fader_fires_nothing);
  RUN_TEST(test_a_tick_at_the_bottom_end_never_fires);
  RUN_TEST(test_a_tick_at_the_top_end_never_fires);
  RUN_TEST(test_ticks_inside_the_travel_fire_alongside_an_end_tick);
  RUN_TEST(test_the_tick_drive_is_capped_below_the_strongest_strength);
  RUN_TEST(test_a_light_finger_pushed_back_by_the_pulse_feels_one_tick_not_a_wall);
  RUN_TEST(test_a_real_move_back_across_after_a_throw_back_still_ticks);
  RUN_TEST(test_a_mode_change_forgets_what_was_told);
  RUN_TEST(test_a_touch_dropout_in_the_window_does_not_fire_the_coast_back);
  RUN_TEST(test_a_config_write_in_the_window_does_not_fire_the_coast_back);
  RUN_TEST(test_a_position_write_in_the_window_does_not_fire_the_coast_back);
  RUN_TEST(test_the_window_ends_on_time_after_a_dropout);
  RUN_TEST(test_a_fader_taken_exactly_on_a_tick_still_feels_it_later);
  RUN_TEST(test_leaving_a_tick_the_fader_was_taken_on_fires_nothing);
  RUN_TEST(test_sweep_whatever_the_pulse_does_to_the_cap_the_invariants_hold);
  RUN_TEST(test_sweep_dropouts_writes_and_stalls_at_any_pass_keep_the_invariants);
  return UNITY_END();
}
