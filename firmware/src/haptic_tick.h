/*
 * Ticks (HAPTIC_TICKS): a light pulse under the hand each time the fader is
 * moved across one of up to four positions, information only. Unlike the
 * notches (haptic_notch.h) a tick never pulls toward its position and never
 * holds the fader there: one short drive against the motion that crossed it,
 * then the fader coasts again, and nothing at all once the hand is off.
 *
 * Pure logic with no hardware access, so it runs in the native_test host tests.
 *
 * Positions are on the 0-255 scale of REG_LAYER_TARGET, as REG_LAYER_NOTCHES
 * holds them (the ticks reuse that register).
 *
 * THE RULE (haptic_tick_step(), once per control pass)
 *
 * What the step keeps (struct HapticTick):
 *   anchor  where the hand last was on a known side of the ticks
 *   told    the last crossing a pulse told the hand: which tick, which way
 *   phase   IDLE, PULSING or QUIET; PULSING and QUIET are the window, timed
 *           from the moment the pulse fired
 *   armed   the anchor is current
 *
 * A crossing is the fader going from the anchor to at least the hysteresis
 * past the nearest tick (haptic_tick_past()). Every crossing moves the anchor
 * to where the fader is. What else it does depends on the state:
 *
 *   UNARMED   no hand, or a write or mode change since the last pass.
 *             Drive 0. A pass with the hand on: anchor = here, armed; that
 *             pass fires nothing.
 *   IDLE      armed, no window. A crossing equal to `told` (same tick, same
 *             way) does nothing: it is the crossing already told, come round
 *             again. Any other crossing fires: told = this crossing, the
 *             pulse starts against the motion, -> PULSING.
 *   PULSING   drive on. A crossing fires nothing (it is the pulse throwing
 *             the cap back, or too soon after it). HAPTIC_TICK_PULSE_MS after
 *             the fire -> QUIET.
 *   QUIET     drive 0. A crossing fires nothing (the cap settling, the hand
 *             taking it forward again). HAPTIC_TICK_REFRACTORY_MS after the
 *             fire -> IDLE.
 *
 *   Hand off, or disarmed by a write (config, tick position), in any state:
 *   drive 0 on that pass and -> UNARMED. PULSING becomes QUIET: the pulse
 *   never resumes. The window keeps running on its own time and `told` is
 *   kept, so a one-pass touch dropout or a write changes nothing but the
 *   anchor.
 *   A mode change (haptic_tick_reset(), from set_mode()) also forgets `told`:
 *   a remote move may have put the fader anywhere, or it was let go for the
 *   idle time, so the hand's next crossing is a new one.
 *   An anchor exactly on a tick is on neither side: it moves to where the
 *   fader is once that is the hysteresis clear of the tick, firing nothing.
 *
 * Invariants, and why each holds:
 *   I1  One hand crossing, at most one pulse, whatever the pulse does to the
 *       cap. After a fire the same tick the same way is `told`; it can fire
 *       again only after another crossing fired, and that needs the fader
 *       back across a tick outside the window (I2: the hand did that).
 *       Neither a dropout nor a write clears `told`.
 *   I2  Every pulse answers a move of the hand across a tick, against that
 *       move; the board's own motion never fires. The pulse's throw-back
 *       and the settle fall inside the window, where nothing fires; outside
 *       it the motor has been off for REFRACTORY - PULSE ms and only the hand
 *       moves the fader. A crossing seen from a fresh anchor (hand just on,
 *       after a write) fires nothing on that pass.
 *   I3  Drive is 0 on the very pass the hand is off: that path returns
 *       before any drive, and leaves QUIET behind.
 *   I4  A pulse drives for less than HAPTIC_TICK_PULSE_MS of time as the
 *       passes see it: PULSING ends on the first pass at or past that, however
 *       few passes ran. (During a stalled loop the PWM stays as the last pass
 *       left it, as in every haptic mode; the watchdog bounds that.)
 *
 * What the rule costs, on purpose:
 *   - A second tick crossed inside the window is silent (a fast sweep skips
 *     ticks), and so is a quick there-and-back inside it.
 *   - After a throw-back, the hand's next crossing of that tick the same way
 *     is silent whenever it comes, also when the hand really went away and
 *     came back without crossing another tick. A mode change ends that.
 *   - Ticks closer than a pulse's throw plus twice the hysteresis may be
 *     told once where the hand crossed two.
 *
 * (The step below is being brought to this rule: the Gate 2 findings on #13.)
 */


#pragma once

#include <stdint.h>

#include "haptic_notch.h"

// How far past a tick, on the 0-255 scale, the fader must go before the
// crossing counts. A hand resting on a tick moves a count or two either way;
// without this margin it would feel a pulse at each of those moves. About
// 0.7 mm on a 60 mm fader. To be tuned on machine 24's faders.
#define HAPTIC_TICK_HYSTERESIS (3)

// How long one tick's pulse drives the motor, in milliseconds. Long enough to
// be felt through the cap, short enough not to move a held fader noticeably.
// To be tuned on machine 24's faders.
#define HAPTIC_TICK_PULSE_MS (8)

// How long after a tick fires no other can, in milliseconds: the pulse and a
// settle (the window, PULSING then QUIET in the rule above). It has to cover
// everything the pulse itself does to the cap; what moves the fader after it
// is taken to be the hand. To be tuned on machine 24.
#define HAPTIC_TICK_REFRACTORY_MS (50)

// The most a tick's pulse drives, below the strongest strength's
// (MOVE_MAX_DUTY): a tick is information, never a push that moves the fader.
#define HAPTIC_TICK_MAX_DRIVE (180)

// Whether the fader moving from `prev` to `now` went past `tick`: `prev`
// strictly on one side of it and `now` at least `hysteresis` past it on the
// other side, clamped to the travel's ends so a tick within `hysteresis` of 0
// or 255 can still be crossed. Starting exactly on the tick and leaving it is
// not a crossing. A tick at 0 or 255 is never crossed: the end stop already
// tells the hand, a pulse there would push the fader off the end it was taken
// to, and nothing can be beyond an end to cross it from.
static inline bool haptic_tick_past(uint8_t prev, uint8_t now, uint8_t tick, uint8_t hysteresis) {
  // (`now` strictly past the tick first: that is what leaves out 0 and 255)
  if (prev < tick) return now > tick && (now == 255 || (uint8_t)(now - tick) >= hysteresis);
  if (prev > tick) return now < tick && (now == 0 || (uint8_t)(tick - now) >= hysteresis);
  return false;
}

// Whether the fader moving from `prev` to `now` crossed one of the first
// `count` positions in `ticks` (1-4, in any order). `prev` is where the fader
// was at the last pulse, or where the hand took it; the caller moves it to
// `now` when this returns true, so a hand resting on a tick feels it once.
//
// Only the tick nearest `now` is looked at (haptic_placed_notch_nearest(), the
// placed notches' search, so the firmware runs one search for both modes): the
// caller asks at every control tick (2 kHz), when the fader has moved a count
// or two at most, so it is never past a tick and already nearer the next one.
// Several ticks crossed at once, as when `prev` is far away, count as one.
// Ticks closer together than twice `hysteresis` may be felt as one.
static inline bool haptic_tick_crossed(uint8_t prev, uint8_t now, const volatile uint8_t *ticks, uint8_t count,
                                       uint8_t hysteresis) {
  return haptic_tick_past(prev, now, haptic_placed_notch_nearest(ticks, count, now), hysteresis);
}

// The drive of a tick's pulse `elapsed_ms` after it fired, for a pulse of
// `drive` (signed: against the motion that crossed the tick): `drive` for
// HAPTIC_TICK_PULSE_MS, then 0, when the fader coasts again.
static inline int16_t haptic_tick_drive(uint16_t elapsed_ms, int16_t drive) {
  return elapsed_ms < HAPTIC_TICK_PULSE_MS ? drive : 0;
}

// The pulse's signed drive for a crossing from `prev` to `now` at `limit`
// (positive) duty: against the motion, so a fader moved up is pushed down.
static inline int16_t haptic_tick_pulse(uint8_t prev, uint8_t now, int16_t limit) {
  return now > prev ? -limit : limit;
}

// HapticTick.firing: no refractory window, or the last pulse's direction
// while its window lasts.
#define HAPTIC_TICK_FIRING_NONE (0)
#define HAPTIC_TICK_FIRING_DOWN (1)  // the fader was moved up across the tick
#define HAPTIC_TICK_FIRING_UP (2)    // the fader was moved down across the tick

// The ticks' state for one fader, stepped once per control tick by
// haptic_tick_step(). Zero is disarmed.
struct HapticTick {
  uint8_t anchor;  // where the fader was at the last crossing, or when the hand took it
  bool armed;      // anchor is current; cleared by haptic_tick_disarm()
  uint8_t firing;  // HAPTIC_TICK_FIRING_*: the last pulse's direction while its refractory window lasts
  uint16_t start;  // millis() (low 16 bits) when it fired
};

// Forget the anchor: the next step re-anchors where the fader is and fires
// nothing. For set_mode() and a config write, so a stale anchor never fires a
// tick with no hand movement.
static inline void haptic_tick_disarm(HapticTick &t) { t.armed = false; }

// Disarm and forget what was told: for set_mode(), when the fader may be
// moved by something other than the hand (a remote move) or has been let go
// for the idle time, so the hand's next crossing is a new one. (Contract
// only for now: nothing is kept as told yet.)
static inline void haptic_tick_reset(HapticTick &t) { haptic_tick_disarm(t); }

// Write one tick position (REG_LAYER_NOTCHES) for the fader stepped by `t`,
// and disarm: a tick moved between the anchor and a held fader would
// otherwise fire with no hand movement. Safe from the I2C ISR: the step
// writes `armed` only where it re-anchors anyway.
static inline void haptic_tick_position_write(HapticTick &t, volatile uint8_t *slot, uint8_t value) {
  *slot = value;
  haptic_tick_disarm(t);
}

// One control tick of HAPTIC_TICKS: the pulse's signed drive, 0 when none.
// `on` is a hand on the fader that may feel haptics (no injection blocking
// it), `here` its position and `nearest` the tick nearest it, both on the
// 0-255 scale, `limit` the strength's drive (positive, at most MOVE_MAX_DUTY),
// `now_ms` millis().
//
// A crossing fires a pulse against the motion, capped at
// HAPTIC_TICK_MAX_DRIVE, for HAPTIC_TICK_PULSE_MS of time as the passes see
// it: the first pass at or past that stops it (during a stalled loop the PWM
// stays on, as in every haptic mode). For HAPTIC_TICK_REFRACTORY_MS from the fire a
// crossing only moves the anchor: the pulse pushing the cap back across the
// tick, and the hand taking it forward again, fire nothing. The hand leaving
// stops the drive at once and disarms.
static inline int16_t haptic_tick_step(HapticTick &t, bool on, uint8_t here, uint8_t nearest, uint8_t limit,
                                       uint16_t now_ms) {
  if (!on || !t.armed) {
    t.armed = on;
    t.firing = HAPTIC_TICK_FIRING_NONE;
    t.anchor = here;
    return 0;
  }
  uint16_t elapsed = now_ms - t.start;
  if (elapsed >= HAPTIC_TICK_REFRACTORY_MS) t.firing = HAPTIC_TICK_FIRING_NONE;  // the window is over
  if (haptic_tick_past(t.anchor, here, nearest, HAPTIC_TICK_HYSTERESIS)) {
    if (!t.firing) {
      // Against the motion (haptic_tick_pulse()'s direction)
      t.firing = here < t.anchor ? HAPTIC_TICK_FIRING_UP : HAPTIC_TICK_FIRING_DOWN;
      t.start = now_ms;
      elapsed = 0;
    }
    t.anchor = here;
  }
  if (!t.firing || elapsed >= HAPTIC_TICK_PULSE_MS) return 0;
  if (limit > HAPTIC_TICK_MAX_DRIVE) limit = HAPTIC_TICK_MAX_DRIVE;
  return t.firing == HAPTIC_TICK_FIRING_UP ? limit : -(int16_t)limit;
}
