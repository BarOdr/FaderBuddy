/*
 * Copyright 2026 Scott Bezek
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

#include <stdint.h>

#define I2C_PROTOCOL_VERSION (5)  // v5: Layer management in firmware, 16-bit haptic config
// The protocol version covers the WIRE FORMAT of the registers below. Bump it
// only for a backwards incompatible change; additive changes that older hosts
// can simply ignore leave it alone. Feature-detect on FW_VERSION instead; hosts
// that hard-fail on an unexpected protocol version would otherwise be bricked by
// a bump they didn't need to care about.

// Magic payload (big-endian) required by REG_ENTER_BOOTLOADER so that a stray or
// corrupt write cannot accidentally reboot a fader into the bootloader.
#define ENTER_BOOTLOADER_MAGIC (0xB0071053UL)

/*
 * Application firmware version, as a packed u16: (major << 8) | minor.
 * Reported at REG_FW_VERSION, and MONOTONICALLY INCREASING, so a host can both
 * feature-gate on it and compare it against a packaged image to decide whether
 * an update is needed. Bump the minor on every released build that changes
 * observable behaviour.
 *
 * Two values are reserved and never reported by a real build:
 *   0x0000 - unused
 *   0xFFFF - what an I2C read returns from firmware that has no FW_VERSION
 *            register at all: the peripheral stops driving SDA for an unknown
 *            register and the bus pulls high. Firmware that old is treated as
 *            version 1.0 - the last unversioned release.
 *
 * Overridable via build flag (-DFW_VERSION=N) so one-off builds can stamp a
 * different version without touching this default.
 */
#define FW_VERSION_MAJOR (1)
#define FW_VERSION_MINOR (14)
#ifndef FW_VERSION
#define FW_VERSION ((FW_VERSION_MAJOR << 8) | FW_VERSION_MINOR)
#endif
#define FW_VERSION_NONE (0xFFFF)  // read back from firmware predating the register

// Minimum firmware version that honours the LAYER_TARGET speed byte. Older
// firmware ignores a 4-byte write completely, so a host MUST check this before
// sending one rather than letting the move be silently dropped.
#define FW_VERSION_MOVE_SPEED (0x0101)  // 1.1

// Minimum firmware version that measures motor characteristics during
// self-calibration and reports them at REG_MOTOR_CAL.
#define FW_VERSION_MOTOR_CAL (0x0102)  // 1.2

// Minimum firmware version that honours REG_ENTER_BOOTLOADER, i.e. that can be
// dropped into the I2C bootloader by a host. Firmware below this predates the
// bootloader and needs a one-time UPDI migration to gain the capability - note
// that installing the bootloader is a fuse change, so it is UPDI-only by
// construction and cannot be bootstrapped over I2C.
//
// This is deliberately an FW_VERSION gate and not a protocol-version bump:
// adding a write-only register that old hosts never touch breaks no existing
// host, and bumping I2C_PROTOCOL_VERSION for it would trip any host that
// validates the protocol version strictly.
#define FW_VERSION_BOOTLOADER_ENTRY (0x0103)  // 1.3

// Minimum firmware version that implements HAPTIC_CENTRE_NOTCH. Older firmware
// stores the config but coasts on the unknown mode (no pull at all), so a host
// that needs the notch checks this; no protocol-version bump, as the mode is
// additive.
#define FW_VERSION_CENTRE_NOTCH (0x0106)  // 1.6

// Minimum firmware version that implements HAPTIC_STEP_NOTCHES. Older
// firmware stores the config but coasts on the unknown mode, as for the
// centre notch; no protocol-version bump.
#define FW_VERSION_STEP_NOTCHES (0x0107)  // 1.7

// Minimum firmware version that implements HAPTIC_PLACED_NOTCHES and
// REG_LAYER_NOTCHES. Older firmware stores the config but coasts on the
// unknown mode, so a fader there stays free; no protocol-version bump.
#define FW_VERSION_PLACED_NOTCHES (0x0108)  // 1.8

// Minimum firmware version that moves on the smooth profile by default and
// implements REG_MOVE_PROFILE. Older firmware moves as MOVE_PROFILE_FAST and
// ignores the register; no protocol-version bump.
#define FW_VERSION_MOVE_PROFILE (0x0109)  // 1.9

// Minimum firmware version that runs the AVR watchdog and implements
// REG_RESET_CAUSE. Older firmware reads back 0xFF bytes; no protocol-version
// bump.
#define FW_VERSION_RESET_CAUSE (0x010A)  // 1.10

// Minimum firmware version that frees its TWI from a held bus instead of
// resetting the chip, and reports the count as byte 2 of REG_RESET_CAUSE.
// Firmware 1.10 answers two bytes there; a third byte read from it is 0xFF.
#define FW_VERSION_BUS_RELEASE (0x010B)  // 1.11

// Minimum firmware version that implements HAPTIC_TICKS. Older firmware stores
// the config but coasts on the unknown mode, so a fader there stays free and
// feels no tick; no protocol-version bump.
#define FW_VERSION_HAPTIC_TICKS (0x010D)  // 1.13


/*
 * I2C Register Map (Protocol Version 5)
 * ======================================
 *
 * Addr | Register Name       | Access  | Type | Description
 * -----|---------------------|---------|------|------------
 * 0x00 | VERSION             | R       | u8   | Protocol version (currently 5)
 * -----|---------------------|---------|------|------------
 * 0x01 | STATE               | R       | u32  | Current state (includes active layer in bits 4-6)
 * -----|---------------------|---------|------|------------
 * 0x02 | (removed in v5)     |         |      | Use REG_LAYER_TARGET instead
 * -----|---------------------|---------|------|------------
 * 0x03 | UPTIME              | R       | u32  | Uptime milliseconds
 * -----|---------------------|---------|------|------------
 * 0x04 | CAL_TOUCH           | W       | N/A  | Recalibrate touch sensor
 * -----|---------------------|---------|------|------------
 * 0x05 | CLEAR_ERROR         | W       | N/A  | Clear error state
 * -----|---------------------|---------|------|------------
 * 0x06 | TOUCH_RAW           | R       | u16  | Raw touch value
 * -----|---------------------|---------|------|------------
 * 0x07 | SELF_CAL            | W       | N/A  | Initiate self calibration of motor/potentiometer
 * -----|---------------------|---------|------|------------
 * 0x08 | SERIAL              | R       | u8[10] | Chip serial number (10 bytes)
 * -----|---------------------|---------|------|------------
 * 0x09 | TOUCH_DELTA         | R       | i16  | Touch delta (sensorData - reference)
 * -----|---------------------|---------|------|------------
 * 0x0A | TOUCH_REF           | R       | u16  | Touch reference value
 * -----|---------------------|---------|------|------------
 * 0x0B | TOUCH_RECAL         | R       | u16  | Touch recalibration count
 * -----|---------------------|---------|------|------------
 * 0x0C | HAPTIC_CONFIG       | R/W     | u32  | Haptic configuration [DEPRECATED - use REG_LAYER_HAPTIC_CONFIG]
 * -----|---------------------|---------|------|------------
 * 0x0D | ACTIVE_LAYER        | R/W     | u8   | Active layer index (0-7)
 * -----|---------------------|---------|------|------------
 * 0x0E | LAYER_TARGET        | R/W     | -    | Layer restore position + optional speed (see below)
 * -----|---------------------|---------|------|------------
 * 0x0F | LAYER_HAPTIC_CONFIG | R/W     | -    | Layer haptic config (layer-addressed, u16)
 * -----|---------------------|---------|------|------------
 * 0x10 | ENTER_BOOTLOADER    | W       | u32  | Write ENTER_BOOTLOADER_MAGIC to reboot into the I2C bootloader
 * -----|---------------------|---------|------|------------
 * 0x11 | FW_VERSION          | R       | u16  | Application firmware version (see FW_VERSION)
 * -----|---------------------|---------|------|------------
 * 0x12 | MOTOR_CAL           | R       |u8[12]| Measured motor characteristics (see below)
 * -----|---------------------|---------|------|------------
 * 0x13 | IDLE_DURATION       | R/W     | u16  | Input idle time in ms (see below)
 * -----|---------------------|---------|------|------------
 * 0x14 | LAYER_NOTCHES       | R/W     |u8[4] | Placed notch positions (layer-addressed, see below; FW 1.8+)
 * -----|---------------------|---------|------|------------
 * 0x15 | MOVE_PROFILE        | R/W     |u8[3] | Move profile: mode + brake time in ms (see below; FW 1.9+)
 * -----|---------------------|---------|------|------------
 * 0x16 | RESET_CAUSE         | R       |u8[3] | Why the app last started + unexpected restarts + bus releases (see below; FW 1.10+, byte 2 FW 1.11+)
 * -----|---------------------|---------|------|------------
 * 0x17 | ...                 |         |      | (free - next production register goes here)
 * -----|---------------------|---------|------|------------
 * 0xF0 | DEBUG_DRIVE         | W       | u8[2]| Open-loop motor drive (DEBUG_DRIVE builds only)
 * -----|---------------------|---------|------|------------
 * 0xF1 | DEBUG_STATUS        | R       |u8[16]| Control-loop internals (DEBUG_DRIVE builds only)
 * -----|---------------------|---------|------|------------
 * 0xF2 | DEBUG_GAINS         | W       | u8[3]| Runtime gain override (DEBUG_DRIVE builds only)
 * -----|---------------------|---------|------|------------
 * 0xF3 | DEBUG_TOUCH         | R/W     | u16  | Injected touch hold in ms, for automated tests (all builds, see below)
 * -----|---------------------|---------|------|------------
 *
 * Protocol:
 * - Simple registers:
 *   - Read:  Write register address, then read N bytes
 *   - Write: Write register address + N data bytes
 * - Layer-addressed registers (0x0E, 0x0F):
 *   - Read:  Write [register, layer], then read N bytes for that layer
 *   - Write: Write [register, layer, ...data] to write to specific layer
 *
 * LAYER_TARGET (0x0E) accepts an OPTIONAL trailing speed byte:
 *   [0x0E, layer, position]        - move at full speed (unchanged behaviour)
 *   [0x0E, layer, position, speed] - move no faster than this
 * Three-byte writes behave exactly as before, so this is backwards compatible
 * and does not change the protocol version. See LAYER_SPEED below.
 * - All multi-byte values are big-endian (MSB first)
 *
 * v5 Breaking Changes from v4:
 * - HAPTIC_CONFIG changed from 32-bit to 16-bit (removed nonce and target position)
 * - STATE register bits 4-6 changed from haptic_config_nonce to active_layer
 * - New layer-addressed protocol for per-layer configuration
 */

// I2C register addresses
#define REG_VERSION 0x00  // Protocol version
#define REG_STATE   0x01  // Current
// 0x02 removed in v5 - use REG_LAYER_TARGET instead
#define REG_UPTIME  0x03
#define REG_CAL_TOUCH 0x04
#define REG_CLEAR_ERROR 0x05
#define REG_TOUCH_RAW 0x06
#define REG_SELF_CAL 0x07
#define REG_SERIAL 0x08  // Chip serial number (10 bytes)
#define REG_TOUCH_DELTA 0x09  // Touch delta (signed 16-bit)
#define REG_TOUCH_REF 0x0A  // Touch reference value (unsigned 16-bit)
#define REG_TOUCH_RECAL 0x0B  // Touch recalibration count (unsigned 16-bit)
// 0x0C removed in v5 - use REG_LAYER_HAPTIC_CONFIG instead
#define REG_ACTIVE_LAYER 0x0D  // Active layer index (R/W, u8)
#define REG_LAYER_TARGET 0x0E  // Layer restore position (layer-addressed, R/W, u8)
#define REG_LAYER_HAPTIC_CONFIG 0x0F  // Layer haptic config (layer-addressed, R/W, u16)
#define REG_ENTER_BOOTLOADER 0x10  // Write ENTER_BOOTLOADER_MAGIC (u32 big-endian) to reboot into the bootloader
#define REG_FW_VERSION 0x11  // Application firmware version (R, u16 big-endian, see FW_VERSION)
#define REG_MOTOR_CAL 0x12  // Measured motor characteristics (R, 12 bytes, see below)
#define REG_IDLE_DURATION 0x13  // Input idle time in ms (R/W, u16 big-endian, see below)
#define REG_LAYER_NOTCHES 0x14  // Placed notch positions (layer-addressed, R/W, u8[4], see below)
#define REG_MOVE_PROFILE 0x15  // Move profile: mode + brake time (R/W, u8 + u16 big-endian, see below)
#define REG_RESET_CAUSE 0x16  // Why the app last started + unexpected restart count + bus release count (R, u8[3], see below)

/*
 * REG_RESET_CAUSE (0x16) - read-only, 3 bytes, FW 1.10+ (byte 2 FW 1.11+).
 *
 * [cause, restarts, bus_releases]. The application runs a hardware watchdog
 * (about 1 s): a board whose main loop stops resets itself instead of
 * holding the shared bus. A board whose I2C interface holds a line low
 * while its CPU runs frees the interface instead (FW 1.11+; in 1.10 it
 * reset the chip). This register lets a host see that either happened.
 *
 * cause     RESET_CAUSE_COLD: power-up (or nothing usable in RAM).
 *           RESET_CAUSE_HANDOFF: the application left on purpose, through
 *           REG_ENTER_BOOTLOADER, and the same image started again.
 *           RESET_CAUSE_UNEXPECTED: the application was running and started
 *           again with no handoff - the watchdog, or another warm reset
 *           (brown-out with the RAM kept, a crash to the reset vector, a
 *           UPDI reset after flashing).
 * restarts  RESET_CAUSE_UNEXPECTED starts since the last cold start,
 *           saturating at 255. A host that sees it grow knows the board
 *           restarted on its own, even when it missed the moment.
 * bus_releases
 *           Times since the last cold start that the board saw the bus held
 *           (neither SDA nor SCL high for 100 ms) and freed its own TWI
 *           (disabled and re-enabled, state machine restarted) without a
 *           reset; one count per hold, saturating at 255. RAM state,
 *           calibration and the touch reference are kept, so nothing needs
 *           resending. A host that sees it grow knows the bus was held; the
 *           other boards on the bus count the same hold. Reading only two
 *           bytes still works as in 1.10.
 *
 * Not the hardware reset flags: the I2C bootloader reads and clears RSTFR
 * before the application starts, so the application keeps its own record in
 * RAM that a warm reset keeps (firmware/src/reset_record.h). Firmware
 * without this register reads back 0xFF bytes (see FW_VERSION_NONE).
 */
#define RESET_CAUSE_COLD (0)
#define RESET_CAUSE_HANDOFF (1)
#define RESET_CAUSE_UNEXPECTED (2)

/*
 * REG_MOVE_PROFILE (0x15) - read/write, 3 bytes, FW 1.9+.
 *
 * How a remote move (a REG_LAYER_TARGET write, a layer change) gets from
 * here to there. A write is [reg, mode, time_hi, time_lo] and is taken whole
 * or not at all; a read is [reg], then [mode, time_hi, time_lo]. It takes
 * effect at the next move: a write during a move is kept until that move
 * ends (a later write replaces it), so the move finishes under the profile
 * it started with; a read until then shows the profile in force.
 *
 * mode  MOVE_PROFILE_SMOOTH (default): the fader moves as fast as it can,
 *       as MOVE_PROFILE_FAST does, and decelerates over the last part of
 *       the travel into the target, without overshoot. The brake is planned
 *       from the speed the fader has, so a short move that never reaches
 *       speed is simply quick.
 *       MOVE_PROFILE_FAST: the move of firmware up to 1.8, full drive from
 *       the first tick and an exponential approach to the target; the
 *       quickest the mechanism moves. `time` is ignored. A write with any
 *       other mode value is ignored.
 * time  the smooth move's brake time, ms: how long the deceleration takes
 *       from the speed the fader has down to its slowest speed. Longer
 *       starts the brake earlier and lands more gently; it does not slow
 *       the rest of the move. MOVE_PROFILE_TIME_MIN_MS to
 *       MOVE_PROFILE_TIME_MAX_MS; a write outside is clamped. 120 by
 *       default (MOVE_BRAKE_TIME_DEFAULT_MS in firmware/src/move_brake.h;
 *       MOVE_PROFILE_TIME_DEFAULT_MS below was the first design's default
 *       and is not what the firmware starts at).
 *
 * In both modes the REG_LAYER_TARGET speed byte still caps the speed of the
 * move. Not stored: every reset starts at MOVE_PROFILE_SMOOTH and the
 * default brake time, so a host that wants another setting writes it again
 * after the fader resets. Firmware without this register moves as
 * MOVE_PROFILE_FAST and reads back 0xFF bytes (see FW_VERSION_NONE).
 */
#define MOVE_PROFILE_FAST (0)
#define MOVE_PROFILE_SMOOTH (1)
// The first design's default move time; the firmware starts at
// MOVE_BRAKE_TIME_DEFAULT_MS (move_brake.h), kept here for test_move_profile.
#define MOVE_PROFILE_TIME_DEFAULT_MS (240)
#define MOVE_PROFILE_TIME_MIN_MS (50)
#define MOVE_PROFILE_TIME_MAX_MS (2000)

// Whether a REG_MOVE_PROFILE mode byte names a profile.
static inline bool move_profile_mode_valid(uint8_t mode) {
  return mode == MOVE_PROFILE_FAST || mode == MOVE_PROFILE_SMOOTH;
}

// The brake time a REG_MOVE_PROFILE write of these two bytes selects.
static inline uint16_t move_profile_time_from_wire(uint8_t high, uint8_t low) {
  uint16_t ms = (uint16_t)(((uint16_t)high << 8) | low);
  if (ms < MOVE_PROFILE_TIME_MIN_MS) return MOVE_PROFILE_TIME_MIN_MS;
  if (ms > MOVE_PROFILE_TIME_MAX_MS) return MOVE_PROFILE_TIME_MAX_MS;
  return ms;
}

/*
 * REG_LAYER_NOTCHES (0x14) - read/write, layer-addressed, FW 1.8+.
 *
 * The positions HAPTIC_PLACED_NOTCHES pulls to, HAPTIC_PLACED_NOTCHES_MAX
 * bytes per layer, on the scale of REG_LAYER_TARGET: 0-255 across the
 * calibrated travel. A write is [reg, layer, p0, p1, p2, p3] and is taken
 * whole or not at all; a read is [reg, layer], then four bytes. The config's
 * count field says how many of the four are used, in any order; the rest are
 * ignored but read back as written. A power-up leaves them 0.
 *
 * Write the positions before the config, so a fader does not feel a notch at
 * the layer's previous positions. They take effect at once, also while the
 * mode is active.
 */
#define HAPTIC_PLACED_NOTCHES_MAX 4

/*
 * REG_IDLE_DURATION (0x13) - read/write, u16 big-endian, milliseconds.
 *
 * How long the fader must be still, and its touch released, before it leaves
 * MODE_INPUT_ACTIVE for MODE_INPUT_IDLE. While INPUT_ACTIVE the fader ignores
 * position writes, so this is the delay between letting go of a fader and the
 * host being able to move it again. A shorter time makes the fader respond
 * sooner after a release. A resting hand is protected by the touch bit, not by
 * this time; the time matters when the touch bit drops out under a hand that
 * does not move, or a hand hovers just off the cap. If a dropout lasts longer
 * than this time the fader goes idle, and a host move starts under the hand
 * until the touch bit returns (then the touch override stops it). Choose the
 * time from measured dropout lengths; the minimum below is a bound on what the
 * firmware accepts, not a recommendation.
 *
 * Not stored: every reset starts at IDLE_DURATION_DEFAULT_MS, so a host that
 * wants another value writes it again after the fader resets. A write outside
 * IDLE_DURATION_MIN_MS..IDLE_DURATION_MAX_MS is clamped to that range; a read
 * returns the value in use. Firmware without this register reads back 0xFFFF
 * (see FW_VERSION_NONE), which is outside the range.
 */
#define IDLE_DURATION_DEFAULT_MS (1000)
#define IDLE_DURATION_MIN_MS (100)
#define IDLE_DURATION_MAX_MS (5000)

// The idle time a REG_IDLE_DURATION write of these two bytes selects.
static inline uint16_t idle_duration_from_wire(uint8_t high, uint8_t low) {
  uint16_t ms = (uint16_t)(((uint16_t)high << 8) | low);
  if (ms < IDLE_DURATION_MIN_MS) return IDLE_DURATION_MIN_MS;
  if (ms > IDLE_DURATION_MAX_MS) return IDLE_DURATION_MAX_MS;
  return ms;
}

/*
 * REG_MOTOR_CAL (0x12) - read-only, 12 bytes.
 *
 * What self-calibration measured about THIS motor, and the feedforward it
 * derived from it. Purely diagnostic: the firmware needs no host involvement
 * to use these, and a host that ignores the register loses nothing.
 *
 * The control law is written against three per-unit plant parameters, because
 * the same duty means different things on different faders (see
 * firmware/ABOUT_MOTOR_CONTROL.md):
 *
 *   breakaway  duty at which the carriage first moves at all
 *   k          ADC counts/sec of cruise per duty count above breakaway
 *   v_jump     the speed motion starts at once breakaway is crossed - the
 *              Stribeck jump, which sets the floor on the on-target deadband
 *
 *   byte  0    valid          1 = measured, 0 = using compiled-in defaults
 *   byte  1    breakaway_rising   duty
 *   byte  2    breakaway_falling  duty
 *   byte  3    k_rising           ADC counts/sec per duty
 *   byte  4    k_falling          ADC counts/sec per duty
 *   bytes 5-6  v_jump_rising      ADC counts/sec, big-endian u16
 *   bytes 7-8  v_jump_falling     ADC counts/sec, big-endian u16
 *   bytes 9-10 vel_min            slowest velocity reference the control law
 *                                 will ask for, ADC counts/sec, big-endian u16
 *   byte 11    deadband           on-target window, ADC counts
 *
 * breakaway and k feed the feedforward (breakaway + v_ref/k) and the velocity
 * loop gain (scaled by 1/k); v_jump sets vel_min and the deadband floor.
 *
 * With valid = 0 the measurement never ran, or ran and produced values outside
 * the plausible range; bytes 1-8 are then zero and 9-11 report the compiled-in
 * defaults actually in use. Trigger a measurement with REG_SELF_CAL.
 */
/*
 * Optional speed byte for LAYER_TARGET writes.
 *
 * A unitless 0-255 speed: 255 is full speed (no limit, the default), and 0 is
 * the slowest the mechanism moves smoothly. The scale is linear in velocity
 * and its ends are the ends of the validated range - roughly 700 ms of full
 * travel at 0, down to 250 ms at 254 - so every value is usable and there are
 * no awkward bounds for a host to know about.
 *
 * It is a velocity cap, not a move scheduler: a shorter move takes
 * proportionally less time rather than being stretched to fill a duration.
 *
 * This is a LIMIT and not a precise speed. It is realised through a
 * friction-dependent plant, so actual timing varies with the fader - expect
 * within roughly 15% of the nominal speed, and about 7% difference between the
 * two directions of travel. Speeds below the bottom of the scale are not
 * reachable at all: the motor cannot sustain continuous rotation there and
 * creeps in stick-slip steps instead, which is why 0 stops where it does.
 *
 * A 3-byte write leaves the layer's stored speed alone, and layers power up at
 * LAYER_SPEED_FULL, so a host that never sends the byte moves at full speed.
 *
 * A host that DOES use the byte should send it on every move, LAYER_SPEED_FULL
 * included: dropping back to a 3-byte write re-applies whatever limit the layer
 * last stored, rather than moving at full speed. Send 3 bytes only when talking
 * to firmware that predates the byte, which ignores a 4-byte write entirely.
 */
#define LAYER_SPEED_SLOWEST (0)
#define LAYER_SPEED_FULL (255)

/*
 * Debug registers live at the top of the address space, not immediately after
 * the production registers, so that adding a real register never has to step
 * over them or leave a hole where they used to be. 0xF0-0xF2 are compiled out
 * of production builds entirely, so nothing on a shipped board answers there.
 * 0xF3 (DEBUG_TOUCH) is the exception: it is in every build, because the only
 * thing it can do is make the fader behave as if a hand were on it, which
 * stops a motor and never starts one.
 */
#define REG_DEBUG_DRIVE 0xF0  // Open-loop motor drive (W, [flags, duty]); DEBUG_DRIVE builds only

/*
 * REG_DEBUG_DRIVE (0xF0) - write-only, present only in DEBUG_DRIVE builds.
 *
 * Write [0xF0, flags, duty] to command the H-bridge directly, bypassing the
 * control loop, for system identification. Writing flags = 0xFF exits open-loop
 * mode. The firmware coasts the motor if a command is not refreshed within
 * 400 ms, or if the fader nears a travel limit.
 */
#define DEBUG_DRIVE_FLAGS_EXIT (0xFF)

// Direction: 2 bits at position 0
#define DEBUG_DRIVE_DIR_bp (0)
#define DEBUG_DRIVE_DIR_bm (0x03 << DEBUG_DRIVE_DIR_bp)
#define DEBUG_DRIVE_DIR_COAST (0)
#define DEBUG_DRIVE_DIR_A     (1)  // Toward the motor end (rising ADC)
#define DEBUG_DRIVE_DIR_B     (2)  // Toward the low end (falling ADC)
#define DEBUG_DRIVE_DIR_BRAKE (3)  // Both low sides on (dynamic braking)

// Decay mode: 1 bit at position 2 (0 = fast/coast, 1 = slow/brake)
#define DEBUG_DRIVE_SLOW_DECAY_bp (2)
#define DEBUG_DRIVE_SLOW_DECAY_bm (1 << DEBUG_DRIVE_SLOW_DECAY_bp)

// PWM prescaler select: 2 bits at position 4
// 0 = DIV4 (19.6 kHz), 1 = DIV256 (306 Hz), 2 = DIV2 (39.2 kHz), 3 = DIV8 (9.8 kHz)
#define DEBUG_DRIVE_CLK_bp (4)
#define DEBUG_DRIVE_CLK_bm (0x03 << DEBUG_DRIVE_CLK_bp)

/*
 * REG_DEBUG_STATUS (0xF1) - read-only, DEBUG_DRIVE builds only.
 * 16 bytes, big-endian: calib_min u16, calib_max u16, target_adc i16,
 * drive i16, velocity i16 (ADC counts/sec), error_x8 i16 (error * 8),
 * loop_hz u16, tick_hz u16.
 */
#define REG_DEBUG_STATUS 0xF1

/*
 * REG_DEBUG_GAINS (0xF2) - write-only, DEBUG_DRIVE builds only.
 * Write [0xF2, index, value_hi, value_lo] to override one control-loop gain at
 * runtime, so tuning doesn't need a reflash per trial. Values are fixed point:
 * the x1000 ones are scaled by 1000, the rest are integers. The law runs in
 * integer arithmetic (move_law.h), so the slope and the deadband land on whole
 * numbers (a fraction is dropped) and KV on Q16 (capped at 0.25).
 */
#define REG_DEBUG_GAINS 0xF2
#define DEBUG_GAIN_VREF_SLOPE  (0)  // velocity reference per ADC count of error, x1000
#define DEBUG_GAIN_KV          (1)  // duty per (ADC count/sec) of velocity error, x1000
#define DEBUG_GAIN_BD_RISING   (2)  // assumed breakaway duty, rising
#define DEBUG_GAIN_BD_FALLING  (3)  // assumed breakaway duty, falling
#define DEBUG_GAIN_K           (11) // assumed ADC counts/sec per duty, both directions
#define DEBUG_GAIN_VEL_MIN     (12) // velocity reference floor, ADC counts/sec
#define DEBUG_GAIN_DEADBAND    (4)  // ADC counts, x1000
#define DEBUG_GAIN_TICK_US     (5)  // control tick period, microseconds
#define DEBUG_GAIN_RAMP_RATE   (6)  // stiction ramp rate, duty per second
#define DEBUG_GAIN_TAKEUP      (7)  // backlash take-up duty ceiling (0 = disabled)
#define DEBUG_GAIN_TAKEUP_RAMP (10) // take-up ceiling ramp rate, duty per second
#define DEBUG_GAIN_CALIB_MIN   (8)  // override calib_min (RAM only, not saved)
#define DEBUG_GAIN_CALIB_MAX   (9)  // override calib_max (RAM only, not saved)

/*
 * REG_DEBUG_TOUCH (0xF3) - read/write, u16 big-endian, milliseconds. In every
 * build (not only DEBUG_DRIVE builds).
 *
 * Touch injection for automated motor-safety tests: a host makes the fader
 * behave as if a hand were on its cap, without a hand.
 *
 *   Write [0xF3, ms_hi, ms_lo]: hold the touch for ms milliseconds, restarting
 *     the time on every write. ms is clamped to DEBUG_TOUCH_MAX_MS, so a host
 *     that dies after a write cannot leave the fader "touched" for longer than
 *     that: the hold ends by itself, with no refresh. A write of 0 releases the
 *     hold now. A write of any other length is discarded.
 *   Read 0xF3: the remaining hold in ms (0 when none). Firmware without the
 *     register does not answer and reads back 0xFFFF, which is above
 *     DEBUG_TOUCH_MAX_MS; that is how a host detects it.
 *
 * The injected touch and the sensed touch are two sources; the touch the
 * fader acts on (STATE_TOUCH) is their OR, so an injected release never masks
 * a real hand. Changes of that OR go through the same path as the sensor's,
 * so the touch override of a remote move, the idle time and tap detection see
 * what a finger would produce. One difference, on purpose: once an injection
 * has touched the fader with no hand on it, haptics do not drive the motor
 * until the fader goes idle or a real hand touches it, so an injection can
 * stop a motor but never start one, during the hold or in the idle time after.
 *
 * Tap detection sees injected holds too: a hold of up to 200 ms is a tap, and
 * two such holds within 200 ms are a double tap (DOUBLE_TAP_NONCE changes and
 * the fader goes idle). A test that does not want that holds longer.
 *
 * STATE_TOUCH_INJECTED (STATE bit 30) is set while a hold is active, so a
 * host can tell a synthetic touch from a real one in every STATE sample.
 * Always 0 from firmware without the register. Not stored: a reset ends any
 * hold.
 */
#define REG_DEBUG_TOUCH 0xF3
#define DEBUG_TOUCH_MAX_MS (2000)

// The hold a REG_DEBUG_TOUCH write of these two bytes selects (0 = release).
static inline uint16_t debug_touch_ms_from_wire(uint8_t high, uint8_t low) {
  uint16_t ms = (uint16_t)(((uint16_t)high << 8) | low);
  return ms > DEBUG_TOUCH_MAX_MS ? DEBUG_TOUCH_MAX_MS : ms;
}

enum Mode : uint8_t {
  MODE_REMOTE_MOVEMENT_IN_PROGRESS = 0,
  MODE_INPUT_ACTIVE                = 1,
  MODE_INPUT_IDLE                  = 2,
  MODE_ERROR                       = 3,
  MODE_SELF_CALIBRATION            = 4,
};

enum HapticMode : uint8_t {
  HAPTIC_NO_HAPTICS              = 0,
  HAPTIC_SMOOTH_WITH_MAGNET_ENDS = 1,
  HAPTIC_DETENTS                 = 2,
  HAPTIC_CENTRE_NOTCH            = 3,  // FW 1.6+; older firmware coasts (see below)
  HAPTIC_STEP_NOTCHES            = 4,  // FW 1.7+; older firmware coasts (see below)
  HAPTIC_PLACED_NOTCHES          = 5,  // FW 1.8+; older firmware coasts (see below)
  HAPTIC_TICKS                   = 6,  // FW 1.13+; older firmware coasts (see below)
};


/*
 * Bitfield definitions: bit position (_bp), bit size (_bs), bit mask (_bm)
 */

// Touch: 1 bit at position 0
#define STATE_TOUCH_bp (0)
#define STATE_TOUCH_bs (1)
#define STATE_TOUCH_bm (((1UL << STATE_TOUCH_bs) - 1) << STATE_TOUCH_bp)

// Mode: 3 bits at position 1
#define STATE_MODE_bp (1)
#define STATE_MODE_bs (3)
#define STATE_MODE_bm (((1UL << STATE_MODE_bs) - 1) << STATE_MODE_bp)

// Active layer: 3 bits at position 4 (replaces haptic_config_nonce in v5)
#define STATE_ACTIVE_LAYER_bp      (4)
#define STATE_ACTIVE_LAYER_bs      (3)
#define STATE_ACTIVE_LAYER_bm      (((1UL << STATE_ACTIVE_LAYER_bs) - 1) << STATE_ACTIVE_LAYER_bp)

// Position: 8 bits at position 7
#define STATE_POSITION_bp            (7)
#define STATE_POSITION_bs            (8)
#define STATE_POSITION_bm            (((1UL << STATE_POSITION_bs) - 1) << STATE_POSITION_bp)

// Position nonce: 2 bits at position 15
#define STATE_POSITION_NONCE_bp            (15)
#define STATE_POSITION_NONCE_bs            (2)
#define STATE_POSITION_NONCE_bm            (((1UL << STATE_POSITION_NONCE_bs) - 1) << STATE_POSITION_NONCE_bp)

// Raw ADC: 11 bits at position 17
#define STATE_RAW_ADC_bp            (17)
#define STATE_RAW_ADC_bs            (11)
#define STATE_RAW_ADC_bm            (((1UL << STATE_RAW_ADC_bs) - 1) << STATE_RAW_ADC_bp)

// Double tap nonce: 2 bits at position 28
#define STATE_DOUBLE_TAP_NONCE_bp   (28)
#define STATE_DOUBLE_TAP_NONCE_bs   (2)
#define STATE_DOUBLE_TAP_NONCE_bm   (((1UL << STATE_DOUBLE_TAP_NONCE_bs) - 1) << STATE_DOUBLE_TAP_NONCE_bp)

// Touch injected: 1 bit at position 30, set while a REG_DEBUG_TOUCH hold is
// active (bit 30 and 31 were unused before; firmware without the register
// always reports 0 here)
#define STATE_TOUCH_INJECTED_bp     (30)
#define STATE_TOUCH_INJECTED_bs     (1)
#define STATE_TOUCH_INJECTED_bm     (((1UL << STATE_TOUCH_INJECTED_bs) - 1) << STATE_TOUCH_INJECTED_bp)

/*
 * Haptic Configuration Bitfields (16-bit format - PROTOCOL VERSION 5+)
 * =====================================================================
 * REMOVED in v5: HAPTIC_NONCE (v4: bits 0-2)
 * REMOVED in v5: HAPTIC_TARGET_POSITION (v4: bits 13-20)
 */

// Haptic mode: 3 bits at position 0
#define HAPTIC_MODE_bp              (0)
#define HAPTIC_MODE_bs              (3)
#define HAPTIC_MODE_bm              (((1U << HAPTIC_MODE_bs) - 1) << HAPTIC_MODE_bp)

// Detent count: 4 bits at position 3. HAPTIC_DETENTS: the number of detents,
// 1-10. HAPTIC_CENTRE_NOTCH reuses the field as the notch half-width in units
// of 8 ADC counts, 1-15 (8-120 counts either side of the calibrated
// midpoint); 0 is rejected like a bad detent count. The notch pulls toward
// the midpoint only inside that window, fading in past the deadband and out
// over the window's outer 16 counts, and coasts outside it. With the default
// deadband (8 counts) a width of 4 or less never reaches full strength, 5
// reaches it at a single count (24 off centre) and 1 never pulls; 6 (48
// counts) is the recommended value. Other modes ignore the field.
#define HAPTIC_DETENT_COUNT_bp      (3)
#define HAPTIC_DETENT_COUNT_bs      (4)
#define HAPTIC_DETENT_COUNT_bm      (((1U << HAPTIC_DETENT_COUNT_bs) - 1) << HAPTIC_DETENT_COUNT_bp)

// Detent strength: 3 bits at position 7
#define HAPTIC_DETENT_STRENGTH_bp   (7)
#define HAPTIC_DETENT_STRENGTH_bs   (3)
#define HAPTIC_DETENT_STRENGTH_bm   (((1U << HAPTIC_DETENT_STRENGTH_bs) - 1) << HAPTIC_DETENT_STRENGTH_bp)

// Step notch half-width: 4 bits at position 10, HAPTIC_STEP_NOTCHES only, in
// units of 8 ADC counts (1-15; 0 is rejected). HAPTIC_STEP_NOTCHES puts a
// detent at each of `count` (2-10) steps, as HAPTIC_DETENTS does, but while
// the fader is touched it pulls only within this half-width of the nearest
// step and is free between the steps; untouched (a release, until the idle
// timeout) it pulls to the nearest step from anywhere, as HAPTIC_DETENTS
// does, so a fader let go between two steps settles on the nearer one; it
// widens to the whole travel only once the touch has been released for 50 ms,
// so a touch glitch does not kick. The notch acts beyond the move deadband,
// so a width of 1-2 (8-16 counts) never pulls under the hand on a fader whose
// deadband is 16-20 counts (up to 1.13); keep it at least deadband/8 + 2. Other modes
// ignore the field (it is not checked); hosts should send 0.
//
// HAPTIC_PLACED_NOTCHES uses the same field for the half-width of its notches,
// with the same limits, and the count field for how many of the
// REG_LAYER_NOTCHES positions it uses (1-4). It pulls only while the fader is
// touched, to the nearest of them, within this half-width, and is free between
// them. Released it applies no force at all, with no settle time as the step
// notches have, so a fader let go stays where it is and the value does not
// change.
//
// HAPTIC_TICKS uses the count field for how many of the REG_LAYER_NOTCHES
// positions it uses (1-4), as ticks: each time the fader is moved across one
// under the hand, one short pulse against the motion (haptic_tick.h), then the
// fader coasts. It never pulls toward a tick or holds the fader on one, and
// released it applies no force at all. The strength field sets the pulse's
// drive (capped below the strongest); the width field is ignored (hosts should
// send 0). A tick at 0 or 255 never fires: the end stop already marks it.
#define HAPTIC_NOTCH_WIDTH_bp       (10)
#define HAPTIC_NOTCH_WIDTH_bs       (4)
#define HAPTIC_NOTCH_WIDTH_bm       (((1U << HAPTIC_NOTCH_WIDTH_bs) - 1) << HAPTIC_NOTCH_WIDTH_bp)

// Reserved: 2 bits at position 14-15 (must be 0)