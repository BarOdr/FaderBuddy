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
 */

#pragma once

#include <stdint.h>

// How far past a tick, on the 0-255 scale, the fader must go before the
// crossing counts. A hand resting on a tick moves a count or two either way;
// without this margin it would feel a pulse at each of those moves. About
// 0.7 mm on a 60 mm fader. To be tuned on machine 24's faders.
#define HAPTIC_TICK_HYSTERESIS (3)

// How long one tick's pulse drives the motor, in milliseconds. Long enough to
// be felt through the cap, short enough not to move a held fader noticeably.
// To be tuned on machine 24's faders.
#define HAPTIC_TICK_PULSE_MS (8)

// Whether the fader moving from `prev` to `now` crossed one of the first
// `count` positions in `ticks`. `prev` is where the fader was at the last
// pulse, or where the hand took it; the caller moves it to `now` when this
// returns true, so a hand resting on a tick feels it once. A crossing needs
// `prev` strictly on one side of a tick and `now` at least `hysteresis` past it
// on the other side (clamped to the travel's ends, so a tick within
// `hysteresis` of 0 or 255 can still be crossed). Starting exactly on a tick
// and leaving it is not a crossing. Several ticks crossed at once count as one.
// The bytes are volatile as the I2C ISR writes them.
static inline bool haptic_tick_crossed(uint8_t prev, uint8_t now, const volatile uint8_t *ticks, uint8_t count,
                                       uint8_t hysteresis) {
  (void)prev;
  (void)now;
  (void)ticks;
  (void)count;
  (void)hysteresis;
  return false;
}

// The drive of a tick's pulse `elapsed_ms` after it fired, for a pulse of
// `drive` (signed: against the motion that crossed the tick): `drive` for
// HAPTIC_TICK_PULSE_MS, then 0, when the fader coasts again.
static inline int16_t haptic_tick_drive(uint8_t elapsed_ms, int16_t drive) {
  (void)elapsed_ms;
  (void)drive;
  return 0;
}

// The pulse's signed drive for a crossing from `prev` to `now` at `limit`
// (positive) duty: against the motion, so a fader moved up is pushed down.
static inline int16_t haptic_tick_pulse(uint8_t prev, uint8_t now, int16_t limit) {
  (void)prev;
  (void)now;
  (void)limit;
  return 0;
}
