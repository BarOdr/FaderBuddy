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

// Whether the fader moving from `prev` to `now` went past `tick`: `prev`
// strictly on one side of it and `now` at least `hysteresis` past it on the
// other side, clamped to the travel's ends so a tick within `hysteresis` of 0
// or 255 can still be crossed. Starting exactly on the tick and leaving it is
// not a crossing.
static inline bool haptic_tick_past(uint8_t prev, uint8_t now, uint8_t tick, uint8_t hysteresis) {
  if (prev < tick) return now == 255 || (now > tick && (uint8_t)(now - tick) >= hysteresis);
  if (prev > tick) return now == 0 || (now < tick && (uint8_t)(tick - now) >= hysteresis);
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
static inline int16_t haptic_tick_drive(uint8_t elapsed_ms, int16_t drive) {
  return elapsed_ms < HAPTIC_TICK_PULSE_MS ? drive : 0;
}

// The pulse's signed drive for a crossing from `prev` to `now` at `limit`
// (positive) duty: against the motion, so a fader moved up is pushed down.
static inline int16_t haptic_tick_pulse(uint8_t prev, uint8_t now, int16_t limit) {
  return now > prev ? -limit : limit;
}
