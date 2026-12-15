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

#include <Arduino.h>
#include <util/delay.h>
#include <Wire.h>
#include <ptc_touch.h>
#include <EEPROM.h>

#include "shared/i2c_data.h"
#include "shared/bootloader_protocol.h"
#include "util.h"
#include "motor_cal.h"
#include "motor_control.h"
#include "move_brake.h"
#include "touch_inject.h"
#include "haptic_engage.h"
#include "haptic_notch.h"
#include "haptic_tick.h"
#include "reset_record.h"
#include "wdt_feed.h"

// App metadata footer for the I2C bootloader host (see BL_APP_META_ADDR):
// the two bytes at the fixed end-of-flash address, always equal to the same
// FW_VERSION reported at runtime via REG_FW_VERSION below. Linked to that
// fixed address by -Wl,--section-start=.fw_meta=... in platformio.ini
// (env:fb_app_only); the bootloader does not read this.
extern "C" __attribute__((section(".fw_meta"), used))
const uint8_t FW_VERSION_FOOTER[2] = {
    (uint8_t)((FW_VERSION >> 8) & 0xFF),
    (uint8_t)(FW_VERSION & 0xFF),
};

// Why this start happened, for REG_RESET_CAUSE (reset_record.h). In .noinit,
// so a warm reset - the watchdog above all - leaves it for the next start.
// platformio.ini pins .noinit at 0x3C00 for every app build, so the record
// does not move between firmware versions; the bootloader's RAM ends far
// below it and its stack far above.
__attribute__((section(".noinit"))) ResetRecord reset_record;

// Hardware watchdog (WDT, clocked from the 32 kHz ULP oscillator, so it
// keeps running whatever the main clock does). 1K cycles of its 1.024 kHz
// tick is about 1.0 s; the ULP oscillator's tolerance leaves well over 0.5 s.
// The longest legitimate loop pass is a self-calibration's EEPROM save
// (17 bytes of erase+write, under 100 ms) or the touch recalibration's
// delay(10), so a pass that takes a whole period has stopped, not stalled.
// Not set by fuse: every reset turns it off, so the bootloader never runs
// under it and cannot reset-loop, and setup() turns it on again. Only a
// stopped CPU or loop trips it: a held bus is handled by twi_release() below.
#define WDT_PERIOD WDT_PERIOD_1KCLK_gc

// The fader bus lines on VPORTB (TWI0 default pins: PB0 SCL, PB1 SDA). A bus
// with neither line high for WDT_BUS_STUCK_MS frees this board's TWI once
// (wdt_feed.h, twi_release(), loop() below); no reset.
#define I2C_LINES_bm ((1 << 0) | (1 << 1))
BusWatch bus_watch = {0, false};

#define PIN_LED (PIN_PB2)
#define LED_bm (1 << 2)  // PIN_LED on VPORTB, for direct port access

// Heartbeat blink period for PIN_LED, in ms (25% duty cycle). Overridable via
// build flag (-DDEBUG_LED_BLINK_PERIOD_MS=N) -- e.g. the fixed "old firmware"
// factory test image (see production_tools/programAndTest/factory_test_images/
// old_app_fw0.hex) is built with this halved so it's visually
// distinguishable from current firmware by blink rate alone.
#ifndef DEBUG_LED_BLINK_PERIOD_MS
#define DEBUG_LED_BLINK_PERIOD_MS (512)
#endif

#define PIN_MOTOR_nSLEEP (PIN_PB3)
#define MOTOR_nSLEEP_bm (1 << 3)  // PIN_MOTOR_nSLEEP on VPORTB, for direct port access

// Energizing pin A moves fader toward the motor end
#define PIN_MOTOR_A (PIN_PA4)
#define PIN_MOTOR_B (PIN_PA5)

// Value increases as fader approaches the motor end
#define PIN_FADER (PIN_PA6)

#define PIN_TOUCH (PIN_PC3)

#define PIN_ADDR_0 (PIN_PC2)
#define PIN_ADDR_1 (PIN_PC1)
#define PIN_ADDR_2 (PIN_PC0)

// PWM configuration
#if defined(MILLIS_USE_TIMERA0) || defined(__AVR_ATtinyxy2__)
  #error "This sketch takes over TCA0, don't use for millis here.  Pin mappings on 8-pin parts are different"
#endif

#define MOVEMENT_TIMEOUT_MILLIS (8000)
#define TOUCH_OVERRIDE_DURATION_THRESHOLD (50)
#define REMOTE_MOVEMENT_STEADY_THRESHOLD (300)

// Haptic parameters. Haptics pull toward a target through the same control law
// as remote moves (move_toward()), so there is no separate force model here -
// just where to pull to, and how hard it may push.
#define HAPTIC_MIN_PWM (110)            // Drive cap at strength 0 (slow decay)
#define HAPTIC_MAGNET_RANGE (60)        // Active range for magnetic endpoints (ADC units)

// Tap detection timing
#define TAP_MAX_DURATION (200)            // Maximum tap press duration (ms)
#define DOUBLE_TAP_MAX_INTERVAL (200)     // Maximum time between taps (ms)
#define TAP_MAX_MOVEMENT (10)             // Maximum position change during tap (ADC units)

// Tap detection state machine
enum TapState : uint8_t {
  TAP_NONE = 0,                // No tap in progress
  TAP_FIRST_PRESSED,           // First tap touch detected
  TAP_WAITING_FOR_DOUBLE,      // Waiting to see if second tap occurs
  TAP_SECOND_PRESSED,          // Second tap touch detected
};

// Fixed-rate control tick, so gains and filter time constants keep the same
// meaning regardless of how long touch processing takes on a given loop().
#define CONTROL_TICK_US (500)           // 2 kHz (leaves loop headroom for touch)
// The velocity estimate's smoothing time constant is MOVE_VEL_TAU_US (4 ms)
// and the position filter's coefficient MOVE_POS_ALPHA_Q16 (0.05), in
// move_law.h with the fixed-point law that uses them.

// Live gains - declared in motor_control.h, derived by motor_cal.cpp, defined
// here alongside the control law that consumes them. DEBUG_DRIVE builds let a
// host overwrite them at runtime via REG_DEBUG_GAINS.
MoveLaw move_law = {
  {MOVE_BD_FALLING, MOVE_BD_RISING},
  {MOVE_Q16_ONE / MOVE_K_DEFAULT, MOVE_Q16_ONE / MOVE_K_DEFAULT},
  MOVE_KV_Q16, MOVE_VEL_MIN, MOVE_DEADBAND, MOVE_TAKEUP_DUTY,
};
#if DEBUG_DRIVE
// Runtime-tunable copies, so gain sweeps don't need a reflash per trial.
uint16_t move_vref_slope = MOVE_VREF_SLOPE;
uint16_t move_ramp_rate = MOVE_RAMP_RATE;
uint16_t move_takeup_ramp_rate = MOVE_TAKEUP_RAMP_RATE;
#else
#define move_vref_slope MOVE_VREF_SLOPE
#define move_ramp_rate MOVE_RAMP_RATE
#define move_takeup_ramp_rate MOVE_TAKEUP_RAMP_RATE
#endif

// Control-loop state, in the fixed-point scales of move_law.h: positions and
// the ramps in Q8, velocities whole.
int32_t input_pos_q8 = 0;               // filtered position, ADC counts in Q8
int32_t stiction_ramp_q8 = 0;           // extra drive ramped in while stalled, Q8 duty
uint16_t move_max_velocity = MOVE_VEL_UNLIMITED;  // 0 = unlimited
int32_t drive_ceiling_q8 = (int32_t)MOVE_MAX_DUTY << MOVE_POS_SHIFT;  // take-up ceiling, re-armed on direction change
int8_t move_direction = 0;              // commanded direction of the move in progress
int32_t velocity_est = 0;               // ADC counts/sec, + toward the motor end
int32_t last_control_pos_q8 = 0;
// The smooth profile's plan (move_brake.h) and REG_MOVE_PROFILE's setting:
// the profile and the brake time of the next move. Both are written only by
// the main loop and read by the request ISR, as idle_duration_ms below.
MoveBrake move_brake = {};
volatile uint8_t move_profile_mode = MOVE_PROFILE_SMOOTH;
volatile uint16_t move_profile_time_ms = MOVE_BRAKE_TIME_DEFAULT_MS;
uint32_t last_control_tick_us = 0;
uint32_t last_control_exec_us = 0;
// Measured interval of the current tick. Written by loop() on every tick before
// motor_update() reads it, so it needs no initialiser (one would cost 4 bytes
// of flash for the .data image).
uint32_t control_dt_us;
#if DEBUG_DRIVE
uint16_t control_tick_period_us = CONTROL_TICK_US;  // runtime-tunable for sweeps
#else
#define control_tick_period_us CONTROL_TICK_US
#endif

// Touch state
// Below this reading the PTC library starts counting towards a release.
static constexpr int16_t TOUCH_RELEASE_DELTA = 50;
cap_sensor_t touch_sensor;
uint16_t touch_recal_count = 0;  // Count of touch recalibrations since boot

// I2C slave base address (before A0/A1/A2 jumpers are applied)
const uint8_t I2C_BASE_ADDRESS = 0x20;

// EEPROM calibration storage. The magic changes whenever the layout does; an
// older record simply fails validation and the unit falls back to defaults
// until self-calibration is run again, which it needs anyway.
#define EEPROM_CALIBRATION_ADDR 0
#define EEPROM_CALIBRATION_MAGIC 0xCAF1  // Magic number to validate EEPROM data

struct CalibrationData {
  uint16_t magic;         // Magic number for validation
  uint16_t calib_min;     // Minimum ADC value (fader at one end)
  uint16_t calib_max;     // Maximum ADC value (fader at other end)
  MotorCalData motor;     // Per-unit motor characterisation (valid=0 if absent)
  uint16_t checksum;      // Simple checksum for data integrity
};

uint16_t input_calib_min = 40;
uint16_t input_calib_max = 1010;

int16_t target_adc = 512;
uint8_t current_register = REG_VERSION;  // Track which register was last accessed

// Haptic configuration storage
uint32_t haptic_config = 0;  // Bit-packed haptic configuration register (currently active layer's config)

// Layer state storage (27 bytes total) - Protocol v5+
uint16_t layer_haptic_configs[8];      // 16 bytes - 16-bit haptic config per layer
uint8_t layer_restore_positions[8];    // 8 bytes - restore position per layer (0-255)
uint8_t layer_speeds[8];               // 8 bytes - per-layer move speed (see LAYER_SPEED_*)
// 32 bytes - placed notch positions per layer (REG_LAYER_NOTCHES). The ISR
// writes them directly and the main loop reads them a byte at a time.
volatile uint8_t layer_notches[8][HAPTIC_PLACED_NOTCHES_MAX];
uint8_t active_layer = 0;              // 1 byte - currently active layer (0-7)
// HAPTIC_TICKS (haptic_tick.h): where the fader was at the last pulse or when
// the hand took it, whether that is current (cleared by set_mode() and a config
// write, so a stale position never fires a tick), where the fader came from
// to the last tick crossed (the pulse's direction), and the control ticks since
// that pulse started, held at 255 (no wrap that could start it again).
struct TickState {
  uint8_t anchor;
  bool armed;
  uint8_t from;
  uint8_t passes;
} ticks;
uint8_t pending_layer_change = 0xFF;   // 1 byte - deferred layer change (0xFF = none, 0-7 = layer)
uint8_t queried_layer = 0;             // 1 byte - for layer-addressed read protocol

const int16_t WINDOW_SIZE = 8;
int16_t position_window_upper = WINDOW_SIZE;
int16_t position_window_lower = 0;
int16_t position = 0;

uint32_t state = (Mode::MODE_INPUT_IDLE << STATE_MODE_bp);

// ============================================================================
// ISR <-> Main Loop Communication
// ============================================================================
// All variables used to pass data between ISR and main loop are prefixed with i2c_

// Main loop -> ISR communication (outgoing state for I2C reads)
volatile uint32_t i2c_outgoing_state = (Mode::MODE_INPUT_IDLE << STATE_MODE_bp);  // same as state; a constant keeps it out of the startup code

// ISR -> Main loop communication (incoming requests from I2C writes)
volatile bool i2c_clear_error_request = false;
volatile bool i2c_self_cal_request = false;
volatile bool i2c_enter_bootloader_request = false;  // set when a valid REG_ENTER_BOOTLOADER arrives
volatile uint8_t i2c_layer_change_request = 0xFF;  // 0xFF = none, 0-7 = layer

struct LayerTargetWrite {
  uint8_t layer;
  uint8_t target;
  uint8_t speed;     // optional move speed (see LAYER_SPEED_*)
  bool has_speed;    // false = 3-byte write, leave the layer's speed as-is
  bool valid;
};
volatile LayerTargetWrite i2c_layer_target_write = {0, 0, LAYER_SPEED_FULL, false, false};

struct LayerHapticWrite {
  uint8_t layer;
  uint16_t config;
  bool valid;
};
volatile LayerHapticWrite i2c_layer_haptic_write = {0, 0, false};

#if DEBUG_DRIVE
// ---------------------------------------------------------------------------
// Open-loop drive register (system identification only; not built into the
// production firmware). Lets a host command a raw duty/decay/PWM-frequency
// combination so duty->velocity and friction breakaway can be measured
// directly instead of inferred from closed-loop behaviour.
// ---------------------------------------------------------------------------
#define DEBUG_DRIVE_WATCHDOG_MS (400)  // Auto-coast if the host stops refreshing
#define DEBUG_DRIVE_EDGE_MARGIN (30)   // ADC counts of endstop keep-out

volatile bool i2c_debug_gain_valid = false;
volatile uint8_t i2c_debug_gain_index = 0;
volatile int16_t i2c_debug_gain_value = 0;

volatile bool i2c_debug_drive_valid = false;
volatile uint8_t i2c_debug_drive_flags = 0;
volatile uint8_t i2c_debug_drive_duty = 0;

bool debug_drive_active = false;
int16_t debug_drive_value = 0;
bool debug_drive_slow_decay = false;
bool debug_drive_brake = false;
uint32_t debug_drive_last_update = 0;

// Snapshot of control-loop internals for REG_DEBUG_STATUS
int32_t debug_status_velocity = 0;
int32_t debug_status_error_q8 = 0;
uint16_t debug_status_loop_hz = 0;
uint16_t debug_status_tick_hz = 0;
uint16_t debug_loop_count = 0;
uint16_t debug_tick_count = 0;
uint32_t debug_rate_window_start = 0;
#endif

uint32_t remote_movement_start = 0;
uint32_t touch_state_change_millis = 0;
// The sensed and the injected touch; STATE_TOUCH is their OR (touch_inject.h).
TouchSources touch_sources = TOUCH_SOURCES_INIT;
void touch_refresh(int8_t sensed);
uint32_t remote_movement_steady_start = 0;
uint32_t input_last_change_millis = 0;
// REG_IDLE_DURATION: written only by the main loop (from i2c_idle_duration_write),
// read by the I2C request ISR, which runs with interrupts off, so it sees a whole
// value as long as the main loop updates it with interrupts disabled.
volatile uint16_t idle_duration_ms = IDLE_DURATION_DEFAULT_MS;
volatile uint16_t i2c_idle_duration_write = 0;  // 0: no write pending
// REG_MOVE_PROFILE: a pending write, applied by the main loop.
volatile uint8_t i2c_move_profile_mode = 0;
volatile uint16_t i2c_move_profile_time = 0;  // 0: no write pending
uint16_t remote_movement_start_position = 0;

// Tap detection state
TapState tap_state = TAP_NONE;
uint32_t tap_timestamp = 0;          // Timestamp of last tap-related event for duration/timeout tracking
uint16_t tap_position_start = 0;     // Raw ADC value when first touch started
uint8_t double_tap_nonce = 0;

bool pending_report_on_idle = false;

bool pending_calibrate_touch = false;
void calibrate_touch();
void reset_tap_detection();

// Forward declarations for layer management functions (Protocol v5+)
void request_layer_change(uint8_t new_layer);
void apply_layer_change(uint8_t new_layer);
void write_layer_target(uint8_t layer, uint8_t target);
void apply_move_speed(uint8_t speed);
void write_layer_haptic_config(uint8_t layer, uint16_t config);

Mode get_mode() {
  return static_cast<Mode>((state & STATE_MODE_bm) >> STATE_MODE_bp);
}

void set_mode(Mode mode) {
  state = (state & ~STATE_MODE_bm) | (mode << STATE_MODE_bp);
  ticks.armed = false;

  if (mode != MODE_REMOTE_MOVEMENT_IN_PROGRESS) {
    // Any fresh movement starts without accumulated stiction ramp.
    stiction_ramp_q8 = 0;
  } else {
    // A commanded move is not local input, so drop any pending position-nonce
    // report - the host must not see the echo of its own command as a user move.
    pending_report_on_idle = false;
  }

  // Reset tap detection when entering modes where taps shouldn't be detected
  if (mode != MODE_INPUT_IDLE && mode != MODE_INPUT_ACTIVE) {
    reset_tap_detection();
  }
}

// Into MODE_INPUT_IDLE as if the fader had been idle for idle_duration_ms
// already at `now`, so the idle report is due at once (the end of a move, a
// double tap). One copy for the three callers (flash).
__attribute__((noinline)) static void set_mode_idle_at(uint32_t now) {
  input_last_change_millis = now - idle_duration_ms;
  set_mode(MODE_INPUT_IDLE);
}

// ============================================================================
// Motor drive
// ============================================================================
// Declared in motor_control.h, which carries the bridge's truth table.
#define MOTOR_A_bm (1 << 4)
#define MOTOR_B_bm (1 << 5)

int16_t motor_drive_value = 0;  // Last applied signed drive, for status/LED

// Apply a signed motor drive.
//   drive > 0 pushes toward the motor end (rising ADC), < 0 toward the low end.
//   |drive| is 0..254, matching the TCA0 split-mode period.
//
// slow_decay selects how the off-portion of each PWM cycle is handled:
//   false (fast decay): PWM alternates drive <-> coast. Winding current decays
//     through the body diodes each cycle, so at high PWM frequency the average
//     current is far below what the duty implies and low-duty torque collapses.
//   true (slow decay): PWM alternates drive <-> brake, keeping current
//     circulating through the bridge. Average current (and torque) tracks duty
//     much more linearly, which is what lets us run an inaudible carrier
//     without losing low-speed authority.
void motor_set(int16_t drive, bool slow_decay, MotorIdle idle_mode) {
  if (drive > 254) drive = 254;
  if (drive < -254) drive = -254;
  motor_drive_value = drive;

  if (drive == 0) {
    // Set the static pin levels before releasing the pins from the timer, so
    // handover can't briefly present a drive combination.
    if (idle_mode == MOTOR_IDLE_BRAKE) {
      VPORTA.OUT |= (MOTOR_A_bm | MOTOR_B_bm);
    } else {
      VPORTA.OUT &= ~(MOTOR_A_bm | MOTOR_B_bm);
    }
    TCA0.SPLIT.CTRLB = 0;
    return;
  }

  uint8_t mag = (drive > 0) ? (uint8_t)drive : (uint8_t)(-drive);

  if (!slow_decay) {
    TCA0.SPLIT.HCMP1 = (drive > 0) ? mag : 0;
    TCA0.SPLIT.HCMP2 = (drive > 0) ? 0 : mag;
    TCA0.SPLIT.CTRLB = (TCA_SPLIT_HCMP1EN_bm | TCA_SPLIT_HCMP2EN_bm);
  } else {
    // Hold the leading pin high from PORT and PWM the trailing pin between
    // drive (low) and brake (high), so its high fraction is the inverse duty.
    if (drive > 0) {
      VPORTA.OUT |= MOTOR_A_bm;
      TCA0.SPLIT.HCMP2 = 254 - mag;
      TCA0.SPLIT.CTRLB = TCA_SPLIT_HCMP2EN_bm;
    } else {
      VPORTA.OUT |= MOTOR_B_bm;
      TCA0.SPLIT.HCMP1 = 254 - mag;
      TCA0.SPLIT.CTRLB = TCA_SPLIT_HCMP1EN_bm;
    }
  }
}

// At zero drive both the decay mode and the duty are irrelevant, so these two
// are the whole vocabulary of "stop": coast leaves the fader free to move,
// brake holds it against motion.
void motor_coast() { motor_set(0, false, MOTOR_IDLE_COAST); }
void motor_brake() { motor_set(0, false, MOTOR_IDLE_BRAKE); }

// Configure TCA0 for a single, permanently inaudible PWM carrier.
// Movement used to drop to DIV256 (306 Hz) because at 19.6 kHz with drive/coast
// PWM the motor needed ~190 duty to break away at all. Slow-decay drive (see
// motor_set) restores low-duty torque at the high carrier, so the audible
// carrier is no longer needed anywhere.
void setup_tca0() {
  // TakeOver TCA0 for PWM
  takeOverTCA0();

  // Enable split mode
  TCA0.SPLIT.CTRLD = TCA_SPLIT_SPLITM_bm;
  
  // Configure TCA0 for single-slope PWM
  // HCMPnEN bit: port output register for the corresponding WO[n+3] pin
  // PA4=WO4=HCMP1, PA5=WO5=HCMP2
  TCA0.SPLIT.CTRLB = (TCA_SPLIT_HCMP1EN_bm | TCA_SPLIT_HCMP2EN_bm);
  TCA0.SPLIT.HPER  = 254;
  TCA0.SPLIT.HCMP1 = 0;
  TCA0.SPLIT.HCMP2 = 0;

  TCA0.SPLIT.CTRLA = TCA_SPLIT_ENABLE_bm | TCA_SPLIT_CLKSEL_DIV4_gc;  // 19.6 kHz
}

// Big-endian multi-byte replies. Consolidating these into helpers rather than
// writing the bytes out at each call site is worth real flash on this part -
// every Wire.write() is a call, and the register handler has a lot of them.
void i2c_write_u16(uint16_t v) {
  uint8_t b[2] = {(uint8_t)(v >> 8), (uint8_t)v};
  Wire.write(b, 2);
}

void i2c_write_u32(uint32_t v) {
  uint8_t b[4] = {(uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v};
  Wire.write(b, 4);
}

// I2C request handler - called when master requests data
// IMPORTANT: This runs in ISR context - only read i2c_ prefixed state!
void onI2cRequest() {
  uint8_t r = current_register;
  if (r == REG_VERSION) {
      Wire.write(I2C_PROTOCOL_VERSION);
  } else if (r == REG_FW_VERSION) {
      i2c_write_u16(FW_VERSION);
  } else if (r == REG_STATE) {
      // Snapshot once: the main loop can update i2c_outgoing_state between
      // byte writes, which would hand the controller a torn value.
      i2c_write_u32(i2c_outgoing_state);
  } else if (r == REG_UPTIME) {
      i2c_write_u32(millis());
  } else if (r == REG_TOUCH_RAW) {
      i2c_write_u16(touch_sensor.sensorData);
  } else if (r == REG_SERIAL) {
      // Read 10-byte serial number from SIGROW
      Wire.write((const uint8_t *)&SIGROW.SERNUM0, 10);
  } else if (r == REG_TOUCH_DELTA) {
      // Touch delta (signed 16-bit): sensorData - reference
      i2c_write_u16((uint16_t)ptc_get_node_delta(&touch_sensor));
  } else if (r == REG_TOUCH_REF) {
      // Touch reference value (unsigned 16-bit)
      i2c_write_u16(touch_sensor.reference);
  } else if (r == REG_TOUCH_RECAL) {
      // Touch recalibration count (unsigned 16-bit)
      i2c_write_u16(touch_recal_count);
#if DEBUG_DRIVE
  } else if (r == REG_DEBUG_STATUS) {
      int16_t vel = (int16_t)debug_status_velocity;
      int16_t err_x8 = (int16_t)(debug_status_error_q8 / (MOVE_POS_ONE / 8));  // truncated, as the float cast was
      const uint16_t vals[9] = {
        input_calib_min, input_calib_max, (uint16_t)target_adc,
        (uint16_t)motor_drive_value, (uint16_t)vel, (uint16_t)err_x8,
        debug_status_loop_hz, debug_status_tick_hz,
        move_max_velocity,
      };
      for (uint8_t i = 0; i < 9; i++) i2c_write_u16(vals[i]);
#endif
  } else if (r == REG_MOTOR_CAL) {
      const uint8_t vals[12] = {
        motor_cal.valid,
        motor_cal.bd[MOTORCAL_RISING], motor_cal.bd[MOTORCAL_FALLING],
        motor_cal.k[MOTORCAL_RISING], motor_cal.k[MOTORCAL_FALLING],
        (uint8_t)(motor_cal.vjump[MOTORCAL_RISING] >> 8),
        (uint8_t)motor_cal.vjump[MOTORCAL_RISING],
        (uint8_t)(motor_cal.vjump[MOTORCAL_FALLING] >> 8),
        (uint8_t)motor_cal.vjump[MOTORCAL_FALLING],
        // What the control law actually runs with, derived or default, so a
        // host can see the outcome without knowing how it is derived.
        (uint8_t)(move_law.vel_min >> 8), (uint8_t)move_law.vel_min,
        (uint8_t)move_law.deadband,
      };
      Wire.write(vals, 12);
  } else if (r == REG_IDLE_DURATION) {
      i2c_write_u16(idle_duration_ms);
  } else if (r == REG_RESET_CAUSE) {
      Wire.write(&reset_record.cause, 3);  // [cause, restarts, bus_releases], adjacent in the record
  } else if (r == REG_MOVE_PROFILE) {
      Wire.write(move_profile_mode);
      i2c_write_u16(move_profile_time_ms);
  } else if (r == REG_DEBUG_TOUCH) {
      i2c_write_u16(touch_inject_remaining(touch_sources, millis()));
  } else if (r == REG_ACTIVE_LAYER) {
      Wire.write(active_layer);
  } else if (r == REG_LAYER_TARGET) {
      // Return restore position for the previously queried layer
      Wire.write(layer_restore_positions[queried_layer]);
  } else if (r == REG_LAYER_HAPTIC_CONFIG) {
      // Return haptic config for the previously queried layer (16 bits, big-endian)
      i2c_write_u16(layer_haptic_configs[queried_layer]);
  } else if (r == REG_LAYER_NOTCHES) {
      Wire.write((const uint8_t *)layer_notches[queried_layer], HAPTIC_PLACED_NOTCHES_MAX);
  }
}

// I2C receive handler - called when master sends data
// IMPORTANT: This runs in ISR context - only set flags/copy data, no state changes!
void onI2cReceive(int howMany) {
  if (howMany == 0) return;

  // First byte is always the register address
  current_register = Wire.read();

  switch (current_register) {
    case REG_CAL_TOUCH:
      pending_calibrate_touch = true;
      break;
    case REG_CLEAR_ERROR:
      // Set flag for main loop to process
      i2c_clear_error_request = true;
      break;
    case REG_SELF_CAL:
      // Set flag for main loop to process
      i2c_self_cal_request = true;
      break;
    case REG_ACTIVE_LAYER:
      if (howMany == 2) {  // register + 1 byte layer index
        uint8_t new_layer = Wire.read() & 0x07;  // Clamp to 0-7
        i2c_layer_change_request = new_layer;
      }
      break;
    case REG_LAYER_TARGET:
    case REG_LAYER_HAPTIC_CONFIG:
    case REG_LAYER_NOTCHES:
      // All three: register + layer index selects the layer for a read, and a
      // longer message writes that layer (one decoding saves flash).
      if (howMany >= 2) {
        uint8_t layer = Wire.read() & 0x07;
        if (howMany == 2) {
          queried_layer = layer;
        } else if (current_register == REG_LAYER_TARGET) {
          if (howMany <= 4) {
            // Write: target position [+ optional speed]. The 3-byte form is
            // the original protocol and leaves the layer's existing speed
            // alone, so old controllers are unaffected.
            i2c_layer_target_write.layer = layer;
            i2c_layer_target_write.target = Wire.read();
            i2c_layer_target_write.has_speed = (howMany == 4);
            i2c_layer_target_write.speed = (howMany == 4) ? Wire.read() : LAYER_SPEED_FULL;
            i2c_layer_target_write.valid = true;
          }
        } else if (current_register == REG_LAYER_HAPTIC_CONFIG) {
          if (howMany == 4) {
            // Write: 2 bytes config (big-endian)
            // Copy data to volatile struct for main loop to process
            i2c_layer_haptic_write.layer = layer;
            i2c_layer_haptic_write.config = ((uint16_t)Wire.read() << 8) | Wire.read();
            i2c_layer_haptic_write.valid = true;
          }
        } else if (howMany == 2 + HAPTIC_PLACED_NOTCHES_MAX) {
          // Write: the positions. Applied here: a position is one byte, and a
          // tick seeing a part of the write is a stale notch for that tick
          // under a hand, nothing more.
          for (uint8_t i = 0; i < HAPTIC_PLACED_NOTCHES_MAX; i++) layer_notches[layer][i] = Wire.read();
        }
      }
      break;
    case REG_IDLE_DURATION:
    case REG_DEBUG_TOUCH:
      // Both are written as register + u16 big-endian; a 1-byte write only
      // selects the register for a read. One decoding saves flash.
      if (howMany == 3) {
        uint8_t high = Wire.read();
        uint8_t low = Wire.read();
        if (current_register == REG_IDLE_DURATION) {
          i2c_idle_duration_write = idle_duration_from_wire(high, low);
        } else {
          // Applied here: only this ISR writes inject_until, and the main
          // loop reads touch_sources with interrupts off (touch_refresh).
          touch_inject_write(touch_sources, millis(), debug_touch_ms_from_wire(high, low));
        }
      }
      break;
    case REG_MOVE_PROFILE:
      // Written as register + mode + u16 big-endian time, taken whole or not
      // at all; a 1-byte write only selects the register for a read.
      if (howMany == 4) {
        uint8_t mode = Wire.read();
        uint8_t high = Wire.read();
        uint8_t low = Wire.read();
        if (move_profile_mode_valid(mode)) {
          i2c_move_profile_mode = mode;
          i2c_move_profile_time = move_profile_time_from_wire(high, low);
        }
      }
      break;
    case REG_ENTER_BOOTLOADER:
      // Reboot into the I2C bootloader, but only if the exact magic payload is
      // present (register + 4 big-endian magic bytes). Only set a flag here; the
      // token write + software reset happen in the main loop (see §8/§9 of
      // ABOUT_I2C_BOOTLOADER.md) -- never touch NVM/reset from ISR context.
      if (howMany == 5) {
        uint32_t magic = ((uint32_t)Wire.read() << 24) |
                         ((uint32_t)Wire.read() << 16) |
                         ((uint32_t)Wire.read() << 8) |
                         ((uint32_t)Wire.read());
        if (magic == ENTER_BOOTLOADER_MAGIC) {
          i2c_enter_bootloader_request = true;
        }
      }
      break;
#if DEBUG_DRIVE
    case REG_DEBUG_GAINS:
      if (howMany == 4) {
        i2c_debug_gain_index = Wire.read();
        i2c_debug_gain_value = (int16_t)(((uint16_t)Wire.read() << 8) | Wire.read());
        i2c_debug_gain_valid = true;
      }
      break;
    case REG_DEBUG_DRIVE:
      if (howMany == 3) {
        i2c_debug_drive_flags = Wire.read();
        i2c_debug_drive_duty = Wire.read();
        i2c_debug_drive_valid = true;
      }
      break;
#endif
    default:
      // Read-only and unknown registers: a write only selects the register.
      // Unread bytes need no draining: Wire empties its buffer at every
      // START and STOP (megaTinyCore's HandleSlaveIRQ), so the discard loops
      // that stood here were dead code; their flash went to the watchdog.
      break;
  }

}

// Checksum over everything in the record except the checksum itself.
uint16_t calibration_checksum(const CalibrationData &cal) {
  uint16_t sum = cal.magic + cal.calib_min + cal.calib_max + cal.motor.valid;
  for (uint8_t i = 0; i < 2; i++) {
    sum += cal.motor.bd[i] + cal.motor.k[i] + cal.motor.vjump[i];
  }
  return sum;
}

// Save calibration data to EEPROM
void saveCalibration() {
  CalibrationData cal;
  cal.magic = EEPROM_CALIBRATION_MAGIC;
  cal.calib_min = input_calib_min;
  cal.calib_max = input_calib_max;
  cal.motor = motor_cal;
  cal.checksum = calibration_checksum(cal);

  EEPROM.put(EEPROM_CALIBRATION_ADDR, cal);
}

// Load calibration data from EEPROM
// Returns true if valid calibration was loaded, false otherwise
bool loadCalibration() {
  CalibrationData cal;
  EEPROM.get(EEPROM_CALIBRATION_ADDR, cal);

  // Validate magic number
  if (cal.magic != EEPROM_CALIBRATION_MAGIC) {
    return false;
  }

  // Validate checksum
  if (cal.checksum != calibration_checksum(cal)) {
    return false;
  }

  // Validate calibration values are reasonable
  if (cal.calib_min >= cal.calib_max) {
    return false;
  }

  if (cal.calib_max - cal.calib_min < 900) {
    // Span is too small, likely invalid
    return false;
  }

  // Load calibration values
  input_calib_min = cal.calib_min;
  input_calib_max = cal.calib_max;
  motor_cal = cal.motor;

  return true;
}

void setup_i2c() {
  // Straight to the port. The three address jumpers are PC0-PC2, read once at
  // boot, and going through pinMode()/digitalRead() for them links both
  // functions (~120 bytes) for no benefit.
  PORTC.PIN0CTRL |= PORT_PULLUPEN_bm;
  PORTC.PIN1CTRL |= PORT_PULLUPEN_bm;
  PORTC.PIN2CTRL |= PORT_PULLUPEN_bm;
  _delay_us(10);  // let the pullups settle before sampling

  // A fitted jumper pulls its pin low, so the bits are inverted. Note the
  // address pins run the opposite way round from the port bits: PIN_ADDR_0 is
  // PC2 and PIN_ADDR_2 is PC0, so the three bits are reversed, not copied.
  uint8_t fitted = (~VPORTC.IN) & 0x07;  // bit n set = jumper on PCn
  uint8_t address = I2C_BASE_ADDRESS +
    ((fitted & (1 << 0)) << 2) +  // PC0 -> A2
    ((fitted & (1 << 1))) +       // PC1 -> A1
    ((fitted & (1 << 2)) >> 2);   // PC2 -> A0

  // Initialize I2C as slave
  Wire.begin(address);
  Wire.onRequest(onI2cRequest);
  Wire.onReceive(onI2cReceive);
}

// Frees the fader bus from whatever this board's TWI holds, without a reset.
// Disabling the slave hands PB0/PB1 back to the port (inputs, so both lines
// float high) and discards the slave state machine, whether it was stretching
// SCL in CLKHOLD or left as a transmitter driving a 0 data bit on SDA after
// the host gave up mid-read. The address in SADDR stays, so re-enabling arms
// the slave for the next START exactly as Wire.begin() did. The SSTATUS write
// clears COLL and BUSERR only: APIF and DIF are cleared by writing SDATA or
// SCMD, never by writing SSTATUS (ABOUT_I2C_BOOTLOADER.md, section 12), so a
// stale one of those, if the ENABLE toggle leaves it, makes the Wire ISR run
// once and end with its SCTRLB write, as after any event. What the toggle
// cannot reach is Wire's own state: its buffer counters are reset at the
// next address match, as after any STOP, but its client_irq_mask keeps
// RXACK set when a read was cut short, so the next read may get one answer
// of 0xFF bytes before Wire recovers (documented in the ABOUT file; not a
// fault to chase). Everything else - RAM state, calibration, the touch
// reference - is untouched, which is the point: in firmware 1.10 the same
// condition reset the chip, and a finger resting on the cap through that
// reset was calibrated in as "no touch". MCTRLB.FLUSH is not used: on this
// part it restarts the host state machine only.
void twi_release() {
  TWI0.SCTRLA = 0;
  TWI0.SSTATUS = TWI_DIF_bm | TWI_APIF_bm | TWI_COLL_bm | TWI_BUSERR_bm;
  TWI0.SCTRLA = TWI_DIEN_bm | TWI_APIEN_bm | TWI_PIEN_bm | TWI_ENABLE_bm;
}

void increment_position_nonce() {
  uint8_t position_nonce = (state & STATE_POSITION_NONCE_bm) >> STATE_POSITION_NONCE_bp;
  position_nonce++;
  position_nonce &= ((1 << STATE_POSITION_NONCE_bs) - 1);
  state &= ~STATE_POSITION_NONCE_bm;
  state |= ((uint32_t)position_nonce << STATE_POSITION_NONCE_bp);// & STATE_POSITION_NONCE_bm;
}

void increment_double_tap_nonce() {
  double_tap_nonce++;
  double_tap_nonce &= ((1 << STATE_DOUBLE_TAP_NONCE_bs) - 1);
  state &= ~STATE_DOUBLE_TAP_NONCE_bm;
  state |= ((uint32_t)double_tap_nonce << STATE_DOUBLE_TAP_NONCE_bp);// & STATE_DOUBLE_TAP_NONCE_bm;
}

void reset_tap_detection() {
  tap_state = TAP_NONE;
}

// How far the carriage has moved since the tap started. Raw ADC deliberately,
// not input_ewma: the filter's lag is comparable to the tap timings being
// judged here, so a filtered value would report movement that already ended.
uint16_t tap_position_delta() {
  uint16_t current_adc = ADC1.RES;
  return (current_adc > tap_position_start) ? (current_adc - tap_position_start)
                                            : (tap_position_start - current_adc);
}

// Drive cap for a 3-bit haptic strength (0-7), in slow-decay duty. Strength 0
// still sits well above breakaway, so the weakest setting can always return
// the carriage to its detent.
int16_t get_strength_max_pwm(uint8_t strength) {
  // Unsigned: the signed 16-bit division would link its own library routine
  // for this one use (FW 1.13 needed the flash)
  return HAPTIC_MIN_PWM + (uint16_t)(strength * (MOVE_MAX_DUTY - HAPTIC_MIN_PWM)) / 7U;
}

// Calculate the nearest detent position in ADC units
// detent_count: number of detents (1-10)
// current_position: current fader position in ADC units
// Returns: ADC value of the nearest detent
uint16_t get_nearest_detent_position(uint8_t detent_count, uint16_t current_position) {
  // Special case: single detent at midpoint
  if (detent_count == 1) {
    return input_calib_min + (input_calib_max - input_calib_min) / 2;
  }

  // For 2+ detents: evenly spaced including endpoints
  uint16_t range = input_calib_max - input_calib_min;

  // Below the calibrated minimum is reachable - self-calibration leaves a
  // buffer inside the physical ends - and the unsigned arithmetic below would
  // wrap a negative offset into a huge index, clamping to the TOP detent and
  // yanking the fader the wrong way at full haptic strength.
  int16_t offset = current_position - input_calib_min;
  if (offset < 0) offset = 0;

  // Calculate which detent index is nearest using rounding
  // detent_index = round(offset * (detent_count - 1) / range)
  // Using integer math: add half the divisor before dividing for rounding
  uint8_t detent_index = ((uint32_t)offset * (detent_count - 1) + range / 2) / range;

  // Clamp to valid range [0, detent_count-1]
  if (detent_index >= detent_count) {
    detent_index = detent_count - 1;
  }

  // Calculate position of that detent
  return input_calib_min + ((uint32_t)detent_index * range) / (detent_count - 1);
}

// ============================================================================
// Layer Management Functions (Protocol v5+)
// ============================================================================

// Request layer change - may be deferred based on current mode
void request_layer_change(uint8_t new_layer) {
  if (new_layer > 7) return;  // Invalid layer
  if (new_layer == active_layer) return;  // Already on this layer

  Mode mode = get_mode();
  if (mode == MODE_ERROR) {
    return;  // Ignore - no deferral
  }

  pending_layer_change = new_layer;  // Defer until appropriate to apply
}

// Enter (or restart) a remote move toward the current target_adc. Every caller
// needs the same three timestamps reset together - a half-reset move either
// times out early or never does.
void begin_remote_move() {
  uint32_t now = millis();
  // The take-up ceiling exists for belt slack on a direction reversal, so it is
  // re-armed when the commanded direction flips - not on every retarget, which
  // would otherwise pin a host that streams position updates at the take-up duty
  // forever.
  int32_t error_q8 = ((int32_t)target_adc << MOVE_POS_SHIFT) - input_pos_q8;
  int8_t dir = (error_q8 > 0) ? 1 : -1;
  bool continuing = (get_mode() == MODE_REMOTE_MOVEMENT_IN_PROGRESS && dir == move_direction);
  if (!continuing) {
    drive_ceiling_q8 = (int32_t)move_law.takeup_duty << MOVE_POS_SHIFT;
  }
  // The smooth profile starts every plan cruising; its first tick decides
  // whether the brake is already due for what is left.
  move_brake_aim(move_brake, error_q8);
  move_direction = dir;
  remote_movement_start = now;
  remote_movement_start_position = move_q8_to_int(input_pos_q8);
  remote_movement_steady_start = now;
  set_mode(MODE_REMOTE_MOVEMENT_IN_PROGRESS);
}

// A layer position (0-255 across the calibrated travel) in ADC counts. One
// function, not one macro per use: the app has little flash left.
__attribute__((noinline)) static uint16_t layer_position_to_adc(uint8_t position) {
  return BOUNDED_LERP_UINT16(position, 0, 255, input_calib_min, input_calib_max);
}

// And back, from ADC counts to a layer position.
__attribute__((noinline)) static uint8_t adc_to_layer_position(uint16_t adc) {
  return BOUNDED_LERP_UINT16(adc, input_calib_min, input_calib_max, 0, 255);
}

// Apply layer change and start movement to new layer's restore position
void apply_layer_change(uint8_t new_layer) {
  // Start movement to new layer's restore position
  target_adc = layer_position_to_adc(layer_restore_positions[new_layer]);
  apply_move_speed(layer_speeds[new_layer]);
  begin_remote_move();

  // Load new layer's haptic config
  haptic_config = layer_haptic_configs[new_layer];

  pending_layer_change = 0xFF;
  active_layer = new_layer;
}

// Write target position to a specific layer
void write_layer_target(uint8_t layer, uint8_t target) {
  if (layer > 7) return;

  if (layer == active_layer) {
    // Starting a move and retargeting one already under way are the same
    // thing. Anything else - the user has control, an error is latched, a
    // calibration is running - leaves the fader alone.
    Mode mode = get_mode();
    if (mode == MODE_INPUT_IDLE || mode == MODE_REMOTE_MOVEMENT_IN_PROGRESS) {
      layer_restore_positions[layer] = target;
      target_adc = layer_position_to_adc(target);
      apply_move_speed(layer_speeds[layer]);
      begin_remote_move();
    }
  } else {
    // Non-active layer - just update restore position
    layer_restore_positions[layer] = target;
  }
}

// Write haptic configuration to a specific layer (16-bit format)
void write_layer_haptic_config(uint8_t layer, uint16_t config) {
  // Validate haptic configuration (haptic_notch.h): reject a bad detent
  // count or notch width
  if (!haptic_config_valid(config)) return;

  // Store config for layer
  layer_haptic_configs[layer] = config;
  ticks.armed = false;

  // If active layer, apply immediately (even during MODE_INPUT_ACTIVE)
  if (layer == active_layer) {
    haptic_config = config;
  }
}

// Fold every completed free-running ADC1 conversion into the position filter.
// Draining on the RESRDY flag rather than sampling RES whenever the main loop
// happens to come around means the filter runs at the ADC's own constant rate
// and never re-uses or tears a result.
uint16_t adc_last_raw = 0;
void adc_drain() {
  while (ADC1.INTFLAGS & ADC_RESRDY_bm) {
    uint16_t adc_val = ADC1.RES;  // reading RES clears RESRDY
    adc_last_raw = adc_val;
    // 2x accumulation; the filter halves it to ADC counts
    input_pos_q8 = move_pos_filter(input_pos_q8, adc_val);
  }
}

// Translate a layer's unitless speed byte into the velocity limit used by the
// control law. LAYER_SPEED_FULL means no limit; below that the byte maps
// linearly in VELOCITY (not in move time) across the validated window, so the
// host-facing scale is a speed dial and equal steps feel like equal changes.
// The window is expressed as full-travel times, so the endpoints are stated in
// the same terms the measurements were taken in; the calibrated span converts
// each to a velocity.
void apply_move_speed(uint8_t speed) {
  if (speed >= LAYER_SPEED_FULL) {
    move_max_velocity = MOVE_VEL_UNLIMITED;
    return;
  }
  // Integer throughout: the result is an ADC-counts/sec limit that the plant
  // only honours to within ~15% anyway, so sub-count precision here would buy
  // nothing and float on this part is not free.
  uint16_t span = input_calib_max - input_calib_min;
  uint16_t slowest = ((uint32_t)span * 1000) / MOVE_SPEED_SLOWEST_MS;
  // The fast endpoint divides 1000 exactly, so it stays in 16-bit arithmetic
  // (span is at most 1023, so span * 4 cannot overflow). The static_asserts
  // keep that true if the endpoint is ever re-measured and changed.
  static_assert(1000 % MOVE_SPEED_FASTEST_MS == 0,
                "MOVE_SPEED_FASTEST_MS must divide 1000 exactly, or use 32-bit math here");
  static_assert(1023UL * (1000 / MOVE_SPEED_FASTEST_MS) <= 65535UL, "span scaling overflows");
  // The smooth profile relies on the limit staying within its velocity cap.
  static_assert(1023UL * (1000 / MOVE_SPEED_FASTEST_MS) <= MOVE_BRAKE_VEL_CAP, "speed limit exceeds the profile's cap");
  uint16_t fastest = span * (1000 / MOVE_SPEED_FASTEST_MS);
  uint16_t adc_per_sec =
      slowest + (uint16_t)(((uint32_t)(fastest - slowest) * speed) / (LAYER_SPEED_FULL - 1));
  // No floor here: the control law re-applies move_vel_min every tick, which is
  // the authoritative clamp and can't go stale if calibration moves it.
  move_max_velocity = adc_per_sec;
}

// Cascade control law, shared by remote moves and haptics: the position loop
// turns error into a velocity reference (never under the Stribeck floor:
// below it the mechanism stick-slips rather than moving, and holding the
// reference there is also what keeps the feedforward clear of breakaway when
// the error is small), the velocity loop delivers it via feedforward (plant
// inverted) plus feedback. Returns signed slow-decay duty, unclamped; the
// caller owns the deadband and the drive ceiling. Fixed point: move_law.h.
// See "The control law" in ABOUT_MOTOR_CONTROL.md for the derivation.
//
// A `smooth` move takes its velocity reference from the profile's plan
// (move_brake.h) in place of the proportional one, and a raised velocity
// gain while it brakes; the haptics and the fast profile keep the
// proportional one and the law's gain. One function for both, so that the
// velocity loop is in the flash once (the ATtiny's is nearly full).
static int16_t control_law(int32_t error_q8, uint16_t max_velocity, bool smooth) {
  int32_t v_ref;
  uint16_t kv_q16 = move_law.kv_q16;
  if (smooth) {
    v_ref = move_brake_step(move_brake, error_q8, velocity_est, move_profile_time_ms, max_velocity, move_law.vel_min,
                            move_law.deadband);
    kv_q16 = move_brake_kv_q16(move_brake, kv_q16);
  } else {
    v_ref = move_vref(error_q8, move_vref_slope, max_velocity, move_law.vel_min);
  }
  return move_drive(v_ref, velocity_est, move_law, kv_q16);
}

// Haptic restoring force toward `target`, capped at `limit` duty. Because the
// control law asks for less speed the closer the carriage gets, a released
// fader decelerates into the detent instead of overshooting it; the user
// holding it just feels the pull saturate at the cap. Coasts in the deadband so
// the fader is free at rest, and fades in past it (haptic_engage.h) so a finger
// resting near the detent is not kicked back and forth across the edge.
// Within `half_width` counts of the target only, fading out toward that edge
// (haptic_notch.h); the centre notch sets it, the other haptics pull from
// anywhere and leave it at its default.
static void haptic_pull(uint16_t target, int16_t limit, int16_t half_width) {
  int32_t error_q8 = ((int32_t)target << MOVE_POS_SHIFT) - input_pos_q8;
  int16_t drive = control_law(error_q8, MOVE_VEL_UNLIMITED, false);
  if (drive > limit) drive = limit;
  if (drive < -limit) drive = -limit;
  motor_set(haptic_shape(move_q8_to_int(error_q8), move_law.deadband, half_width, drive), true, MOTOR_IDLE_COAST);
}

// HAPTIC_TICKS for one control tick (haptic_tick.h): the pulse's drive, 0
// when none. `on` is a hand on the fader that may feel haptics, `here` its
// position and `nearest` the tick nearest it, on the 0-255 scale. Out of line:
// inlined into motor_update() it costs more flash than the call.
__attribute__((noinline)) static int16_t tick_update(bool on, uint8_t here, uint8_t nearest, int16_t limit) {
  uint8_t anchor = ticks.anchor;
  uint8_t passes = ticks.passes;
  if (!on || !ticks.armed) {
    ticks.armed = on;
    passes = 255;  // no pulse
    anchor = here;
  } else if (haptic_tick_past(anchor, here, nearest, HAPTIC_TICK_HYSTERESIS)) {
    // (haptic_tick_crossed(), with the search shared)
    ticks.from = anchor;
    passes = 0;
    anchor = here;
  } else {
    uint8_t n = passes + 1;  // held at 255
    if (n) passes = n;
  }
  ticks.anchor = anchor;
  ticks.passes = passes;
  // Two control ticks (CONTROL_TICK_US) per millisecond
  return haptic_tick_drive(passes >> 1, haptic_tick_pulse(ticks.from, anchor, limit));
}

void motor_update() {
  uint32_t now = millis();

  uint16_t adc_val = adc_last_raw;

  // Velocity for the damping term: differentiate the filtered position, then
  // smooth with a fixed time constant. Dividing by the measured interval
  // rather than the nominal tick keeps the estimate correct even when a tick
  // lands late, and the position is in Q8 fed by a dithered ADC, so its
  // differences stay meaningful well below one ADC count.
  velocity_est = move_velocity_filter(velocity_est, input_pos_q8 - last_control_pos_q8, control_dt_us);
  last_control_pos_q8 = input_pos_q8;

#if DEBUG_DRIVE
  debug_status_velocity = velocity_est;
  debug_status_error_q8 = ((int32_t)target_adc << MOVE_POS_SHIFT) - input_pos_q8;
  debug_tick_count++;
  if (now - debug_rate_window_start >= 500) {
    debug_status_loop_hz = debug_loop_count * 2;
    debug_status_tick_hz = debug_tick_count * 2;
    debug_loop_count = 0;
    debug_tick_count = 0;
    debug_rate_window_start = now;
  }
#endif

  Mode mode = get_mode();

  // If we didn't get a second tap start in time, reset tap detection
  if (tap_state == TAP_WAITING_FOR_DOUBLE) {
    if (now - tap_timestamp > DOUBLE_TAP_MAX_INTERVAL) {
      reset_tap_detection();
    }
  }

  // Hysteresis window: `position` only follows input_ewma once it leaves the
  // window, so ADC noise at rest can't read as user input.
  int16_t new_position = position;
  if (input_pos_q8 > ((int32_t)position_window_upper << MOVE_POS_SHIFT)) {
    position_window_upper = move_q8_to_int(input_pos_q8);
    position_window_lower = position_window_upper - WINDOW_SIZE;
    new_position = position_window_upper;
  } else if (input_pos_q8 < ((int32_t)position_window_lower << MOVE_POS_SHIFT)) {
    position_window_lower = move_q8_to_int(input_pos_q8);
    position_window_upper = position_window_lower + WINDOW_SIZE;
    new_position = position_window_lower;
  }
  if (new_position != position && mode != MODE_REMOTE_MOVEMENT_IN_PROGRESS) {
    // Movement we didn't command is local input: restart the idle timer, and
    // flag a position-nonce bump for when it settles, so the host can tell a
    // user move from the echo of its own command even when the reported 8-bit
    // position ends up unchanged.
    input_last_change_millis = now;
    pending_report_on_idle = true;
  }
  position = new_position;

#if DEBUG_DRIVE
  if (debug_drive_active) {
    int16_t d = debug_drive_value;
    if (now - debug_drive_last_update > DEBUG_DRIVE_WATCHDOG_MS) {
      // Host stopped refreshing - never leave the motor driven unattended
      debug_drive_active = false;
      d = 0;
    } else if ((d > 0 && input_pos_q8 > ((int32_t)(input_calib_max - DEBUG_DRIVE_EDGE_MARGIN) << MOVE_POS_SHIFT)) ||
               (d < 0 && input_pos_q8 < ((int32_t)(input_calib_min + DEBUG_DRIVE_EDGE_MARGIN) << MOVE_POS_SHIFT))) {
      // Don't drive into the endstops
      d = 0;
    }
    motor_set(d, debug_drive_slow_decay,
              debug_drive_brake ? MOTOR_IDLE_BRAKE : MOTOR_IDLE_COAST);
  } else
#endif
  switch (mode) {
    case MODE_REMOTE_MOVEMENT_IN_PROGRESS:
      if (now > remote_movement_start + MOVEMENT_TIMEOUT_MILLIS) {
        // Distinguish a real fault (jam, dead motor, unreachable target) from a
        // fader that arrived but kept dithering across the deadband. The latter
        // is a tuning mismatch, not a failure, and reporting it as an error
        // leaves the fader dead until the host clears it.
        int32_t timeout_error_q8 = ((int32_t)target_adc << MOVE_POS_SHIFT) - input_pos_q8;
        if (timeout_error_q8 < 0) timeout_error_q8 = -timeout_error_q8;
        if (timeout_error_q8 <= ((int32_t)MOVE_TIMEOUT_TOLERANCE << MOVE_POS_SHIFT)) {
          motor_coast();
          set_mode_idle_at(now);
        } else {
          set_mode(Mode::MODE_ERROR);
        }
      } else if ((state & STATE_TOUCH_bm) && now > touch_state_change_millis + TOUCH_OVERRIDE_DURATION_THRESHOLD) {
        set_mode(Mode::MODE_INPUT_ACTIVE);
      } else {
        // Apply pending layer change
        if (pending_layer_change != 0xFF) {
          apply_layer_change(pending_layer_change);
          break;  // Exit switch since state may change
        }
        int32_t error_q8 = ((int32_t)target_adc << MOVE_POS_SHIFT) - input_pos_q8;
        int32_t deadband_q8 = (int32_t)move_law.deadband << MOVE_POS_SHIFT;
        if (error_q8 > deadband_q8 || error_q8 < -deadband_q8) {
          // Ramp in extra drive only while stalled. The feedforward is derived
          // to sit above breakaway, so this should now be rare - it covers
          // measurement error, a cold or stiff unit, and the uncharacterised
          // case.
          int32_t speed = velocity_est < 0 ? -velocity_est : velocity_est;
          if (speed < MOVE_STALL_VELOCITY) {
            stiction_ramp_q8 += move_ramp_step_q8(move_ramp_rate, control_dt_us);
            if (stiction_ramp_q8 > ((int32_t)MOVE_RAMP_MAX << MOVE_POS_SHIFT)) stiction_ramp_q8 = (int32_t)MOVE_RAMP_MAX << MOVE_POS_SHIFT;
          } else if (stiction_ramp_q8 > 0) {
            // Shed it quickly once the carriage breaks free, but not in one
            // step: dropping up to MOVE_RAMP_MAX of drive instantly is itself a
            // relay, and around the stall threshold it chatters. A few tens of
            // ms is far shorter than the coast time, so it still cannot
            // contribute to overshoot.
            stiction_ramp_q8 -= move_ramp_step_q8(MOVE_RAMP_DECAY_RATE, control_dt_us);
            if (stiction_ramp_q8 < 0) stiction_ramp_q8 = 0;
          }
          // The velocity reference: planned by the smooth profile, or the
          // position loop's proportional one (the fast profile, the move of
          // firmware up to 1.8). Then the shared velocity loop plus the stall
          // escape, signed toward the target.
          int16_t ramp = move_q8_to_int(stiction_ramp_q8);
          int32_t u = (int32_t)control_law(error_q8, move_max_velocity, move_profile_mode == MOVE_PROFILE_SMOOTH) +
                      ((error_q8 > 0) ? ramp : -ramp);

          // Drive ceiling opens up over time from the take-up value, easing
          // the motor through belt backlash instead of stepping to full duty.
          drive_ceiling_q8 += move_ramp_step_q8(move_takeup_ramp_rate, control_dt_us);
          if (drive_ceiling_q8 > ((int32_t)MOVE_MAX_DUTY << MOVE_POS_SHIFT)) drive_ceiling_q8 = (int32_t)MOVE_MAX_DUTY << MOVE_POS_SHIFT;
          int16_t limit = move_q8_to_int(drive_ceiling_q8) + ramp;
          if (limit > MOVE_MAX_DUTY) limit = MOVE_MAX_DUTY;

          int16_t drive = (u > limit) ? limit : (u < -limit) ? -limit : (int16_t)u;
          motor_set(drive, true, MOTOR_IDLE_BRAKE);
          remote_movement_steady_start = now;
        } else {
          // On target: hold with the bridge braked until we declare the move
          // finished, so a loose carriage can't drift back out of the window.
          stiction_ramp_q8 = 0;
          motor_brake();
          if (now > remote_movement_steady_start + REMOTE_MOVEMENT_STEADY_THRESHOLD) {
            // Re-centre the hysteresis window on where we stopped. A move
            // that ends with the carriage near a window bound would otherwise
            // let ADC noise read as immediate user input.
            if (input_pos_q8 < ((int32_t)(WINDOW_SIZE / 2) << MOVE_POS_SHIFT)) {
              position_window_lower = 0;
              position_window_upper = WINDOW_SIZE;
            } else if (input_pos_q8 > ((int32_t)(1023 - WINDOW_SIZE / 2) << MOVE_POS_SHIFT)) {
              position_window_upper = 1023;
              position_window_lower = 1023 - WINDOW_SIZE;
            } else {
              position_window_lower = move_q8_to_int(input_pos_q8) - WINDOW_SIZE / 2;
              position_window_upper = position_window_lower + WINDOW_SIZE;
            }
            move_brake_end(move_brake);
            set_mode_idle_at(now);
          }
        }
      }
      break;
    case MODE_INPUT_ACTIVE:
      // Continuously update active layer's restore position
      {
        layer_restore_positions[active_layer] = adc_to_layer_position(position);
      }

      if (now > input_last_change_millis + idle_duration_ms && (state & STATE_TOUCH_bm) == 0 && now > touch_state_change_millis + idle_duration_ms) {
        motor_coast();
        if (pending_report_on_idle) {
          pending_report_on_idle = false;
          increment_position_nonce();
        }
        // Haptics blocked by an injection end here (Gate 2 B1). Other ways
        // into idle leave the block on until a real touch, which only coasts.
        noInterrupts();
        touch_went_idle(touch_sources);
        interrupts();
        set_mode(Mode::MODE_INPUT_IDLE);
      } else {
        // Haptics - extract current mode from haptic_config
        HapticMode haptic_mode = static_cast<HapticMode>((haptic_config & HAPTIC_MODE_bm) >> HAPTIC_MODE_bp);

        int16_t limit = get_strength_max_pwm((haptic_config & HAPTIC_DETENT_STRENGTH_bm) >> HAPTIC_DETENT_STRENGTH_bp);

        // One haptic_pull() call site for every mode (flash: it is then
        // inlined once). `pull` false coasts, as each mode did on its own.
        bool pull = touch_haptics_allowed(touch_sources);
        uint16_t target = 0;
        int16_t half_width = INT16_MAX;  // pull from anywhere
        int16_t tick_out = 0;            // HAPTIC_TICKS' pulse, when not pulling
        uint8_t detent_count = (haptic_config & HAPTIC_DETENT_COUNT_bm) >> HAPTIC_DETENT_COUNT_bp;
        if (haptic_mode == HAPTIC_SMOOTH_WITH_MAGNET_ENDS) {
          // Magnetic endpoints - pull toward calibration limits when near
          if (input_pos_q8 < ((int32_t)(input_calib_min + HAPTIC_MAGNET_RANGE) << MOVE_POS_SHIFT)) {
            target = input_calib_min;
          } else if (input_pos_q8 > ((int32_t)(input_calib_max - HAPTIC_MAGNET_RANGE) << MOVE_POS_SHIFT)) {
            target = input_calib_max;
          } else {
            pull = false;
          }
        } else if (haptic_mode == HAPTIC_DETENTS || haptic_mode == HAPTIC_CENTRE_NOTCH || haptic_mode == HAPTIC_STEP_NOTCHES) {
          if (haptic_mode == HAPTIC_CENTRE_NOTCH) {
            // The centre notch: the single detent's target, but only within
            // its window (the count field is the width), free outside it
            half_width = haptic_notch_half_width(haptic_config);
            detent_count = 1;
          } else if (haptic_mode == HAPTIC_STEP_NOTCHES) {
            // Step notches: the detents' targets, pulled only within the
            // notch width under the hand; released for 50 ms, from anywhere
            // (the snap), so a short touch glitch does not kick
            half_width = haptic_step_notch_half_width(
                haptic_config, haptic_step_notch_held((state & STATE_TOUCH_bm) != 0, now - touch_state_change_millis));
          }
          target = get_nearest_detent_position(detent_count, (uint16_t)move_q8_to_int(input_pos_q8));
        } else if (haptic_mode == HAPTIC_PLACED_NOTCHES || haptic_mode == HAPTIC_TICKS) {
          // Both act only under the hand and apply no force at all released,
          // so a fader let go stays where it is and its value does not change
          bool hand = haptic_placed_notch_under_hand((state & STATE_TOUCH_bm) != 0,
                                                     ptc_get_node_delta(&touch_sensor), TOUCH_RELEASE_DELTA);
          // (the restore position is the fader's, updated just above)
          uint8_t here = layer_restore_positions[active_layer];
          // One search for both: the notch pulled to, the tick looked at
          uint8_t nearest = haptic_placed_notch_nearest(layer_notches[active_layer], detent_count, here);
          if (haptic_mode == HAPTIC_PLACED_NOTCHES) {
            // Placed notches: a pull to the nearest, within the notch width
            half_width = haptic_placed_notch_half_width(haptic_config, hand);
            if (half_width == 0) pull = false;
            target = layer_position_to_adc(nearest);
          } else {
            // Ticks: a crossing gives one short pulse against the motion,
            // then the fader coasts; never a pull toward a tick
            tick_out = tick_update(pull && hand, here, nearest, limit);
            pull = false;
          }
        } else {
          // No haptics for NO_HAPTICS mode (and an unknown mode)
          pull = false;
        }

        if (pull) {
          haptic_pull(target, limit, half_width);
        } else {
          // A tick's pulse (HAPTIC_TICKS), otherwise 0, which coasts. Also
          // when an injection touched the fader with no hand (REG_DEBUG_TOUCH),
          // now or earlier in this active period: no hand to feel the haptics,
          // and an injection must never start the motor (a tick needs `pull`,
          // so tick_out is 0 then).
          motor_set(tick_out, true, MOTOR_IDLE_COAST);
        }
      }
      break;
    case MODE_INPUT_IDLE:
      motor_coast();

      // Apply pending layer change
      if (pending_layer_change != 0xFF) {
        apply_layer_change(pending_layer_change);
        break;  // Exit switch since state may change
      }

      if (now < input_last_change_millis + idle_duration_ms || ((state & STATE_TOUCH_bm) != 0 && now > touch_state_change_millis + TOUCH_OVERRIDE_DURATION_THRESHOLD)) {
        set_mode(Mode::MODE_INPUT_ACTIVE);
      }
      break;
    case MODE_ERROR:
      motor_coast();
      break;
    case MODE_SELF_CALIBRATION:
      switch (motorcal_tick(now, adc_val)) {
        case MOTORCAL_RUNNING:
          break;
        case MOTORCAL_BAD_SPAN:
          // No plausible travel between the endpoints - a disconnected motor or
          // pot, not something a retry fixes.
          set_mode(Mode::MODE_ERROR);
          break;
        case MOTORCAL_DONE:
          // Endpoints and motor characterisation are persisted together, then
          // the carriage goes back to where the layer wanted it - re-lerped,
          // since target_adc came from the bounds we have just replaced.
          saveCalibration();
          target_adc = layer_position_to_adc(layer_restore_positions[active_layer]);
          begin_remote_move();
          break;
      }
      break;
  }

  // TODO: lerp bounds...
  uint8_t pos = adc_to_layer_position(position);
  state &= ~STATE_POSITION_bm;
  state |= pos << STATE_POSITION_bp;

  state &= ~(uint32_t)STATE_RAW_ADC_bm;
  state |= ((uint32_t)adc_val << STATE_RAW_ADC_bp) & (uint32_t)STATE_RAW_ADC_bm;

  // Pack active layer into state (bits 4-6, replacing haptic_config_nonce in v5)
  state &= ~STATE_ACTIVE_LAYER_bm;
  state |= ((uint32_t)active_layer << STATE_ACTIVE_LAYER_bp) & STATE_ACTIVE_LAYER_bm;

#if SERIAL_ENABLED
  static uint32_t last_print;
  if (now - last_print > 200) {
    last_print = now;
    Serial.println("");
    Serial.println(delta, DEC);
    Serial.println(get_position(), DEC);
  }
#endif
}

void setup_touch() {
  ptc_add_selfcap_node(&touch_sensor, PIN_TO_PTC(PIN_TOUCH), 0);
  ptc_node_set_thresholds(&touch_sensor, 200, TOUCH_RELEASE_DELTA);
  ptc_node_set_gain(&touch_sensor, ADC_SAMPNUM_ACC1_gc, ADC_SAMPNUM_ACC1_gc);

  ptc_lib_sm_set_t* settings = ptc_get_sm_settings();
  settings->drift_down_nom = 50;
  settings->drift_up_nom = 50;
  settings->force_recal_delta = 200; // Increase drift recalibration delta?
  settings->touched_max_nom = 255; // Disable automatic recalibration on very long touch
  settings->touched_detect_nom = 2;
  settings->untouched_detect_nom = 2;
}

void setup() {
  // First: nothing else reads or writes the record before it is classified.
  reset_record_boot(reset_record);

#if SERIAL_ENABLED
  Serial.swap(1); // RX/TX on alternate pins
  Serial.begin(115200);
  Serial.println("Hello world!");
#endif

  // Load calibration from EEPROM if available; defaults stand if there is none.
  bool have_calibration = loadCalibration();
  // Unconditional, and after the load either way: the derived gains have no
  // compile-time initialiser, so a unit with no stored calibration still has to
  // run the derivation to pick up the default plant model.
  apply_motor_calibration();
#if SERIAL_ENABLED
  if (have_calibration) {
    Serial.print("Loaded calibration from EEPROM: min=");
    Serial.print(input_calib_min);
    Serial.print(", max=");
    Serial.println(input_calib_max);
  } else {
    Serial.println("No valid calibration found, using defaults");
  }
#else
  (void)have_calibration;
#endif

  // Initialize all layers with default configuration (Protocol v5+). The rest
  // of the layer state starts as the startup code leaves it (0: layer 0,
  // HAPTIC_NO_HAPTICS, notches at 0; the app has little flash left).
  for (uint8_t i = 0; i < 8; i++) {
    layer_restore_positions[i] = 128;  // Default: midpoint
    layer_speeds[i] = LAYER_SPEED_FULL;
  }

  setup_i2c();

  // Direct port setup, for the same reason as the address pins above.
  // PB2 LED, PB3 nSLEEP out; PA4/PA5 motor out; PA6 fader in.
  VPORTB.DIR |= LED_bm | MOTOR_nSLEEP_bm;
  VPORTA.DIR |= MOTOR_A_bm | MOTOR_B_bm;
  VPORTA.DIR &= ~(1 << 6);

  // Set up TCA0 for high-frequency PWM
  setup_tca0();
  
  // Direct to the port, as in loop(): these two calls are the only reason
  // digitalWrite() would be linked in at all, and it costs 160 bytes.
  VPORTB.OUT |= MOTOR_nSLEEP_bm | LED_bm;

  // Init ADC1 for free-running motor fader input.
  // Using ADC1 with raw setup rather than megaTinyCore's analogRead helpers since
  // we need to leave ADC0 free for the PTC touch library.
  init_ADC1();
  ADC1.MUXPOS=0x02; //reads from PA6, ADC1 channel 2
  ADC1.CTRLB = ADC_SAMPNUM_ACC2_gc; // Accumulate 2 readings
  ADC1.CTRLA=ADC_ENABLE_bm|ADC_FREERUN_bm; //start in freerun
  ADC1.COMMAND=ADC_STCONV_bm; //start first conversion!

  // Prime the position filter from a real conversion, so the first control
  // tick doesn't see a huge phantom velocity as the filter slews up from zero.
  while (!(ADC1.INTFLAGS & ADC_RESRDY_bm)) { }
  adc_last_raw = ADC1.RES;
  input_pos_q8 = (int32_t)adc_last_raw << (MOVE_POS_SHIFT - 1);  // raw is 2x
  last_control_pos_q8 = input_pos_q8;
  last_control_tick_us = micros();
  last_control_exec_us = last_control_tick_us;

  setup_touch();
  pending_calibrate_touch = true;

  // Last, so setup() itself never runs under it. The motor is coasting
  // (setup_tca0() left both compares at 0) and the mode is INPUT_IDLE, so a
  // start after a watchdog reset is a still fader waiting for the host.
  _PROTECTED_WRITE(WDT.CTRLA, WDT_PERIOD);
}

// Reboot into the I2C bootloader. Stops the motor, writes the entry token to
// the fixed .noinit RAM location the bootloader reads, and issues a software
// reset. Must run outside ISR context. Never returns.
void enter_bootloader_now() {
  cli();
  // Stop the motor so it doesn't keep driving across the reset.
  TCA0.SPLIT.HCMP1 = 0;
  TCA0.SPLIT.HCMP2 = 0;
  // Both pins low from the port, then released from the timer: what the two
  // digitalWrite(LOW) calls did, the same order as the coast in
  // motor_set(), without linking digitalWrite() (~160 bytes).
  VPORTA.OUT &= ~(MOTOR_A_bm | MOTOR_B_bm);
  TCA0.SPLIT.CTRLB = 0;

  BL_ENTRY_TOKEN = BL_ENTRY_TOKEN_MAGIC;
  reset_record_handoff(reset_record);  // a deliberate restart, not a watchdog
  _PROTECTED_WRITE(RSTCTRL.SWRR, RSTCTRL_SWRE_bm);  // software reset (CCP IOREG protected)
  for (;;) {}  // wait for the reset to take effect
}

// Process I2C requests that were queued by ISR callbacks
// This must be called from main loop (non-ISR context) before motor_update()
void process_i2c_requests() {
  // Local copies of all i2c requests
  bool clear_error = false;
  bool self_cal = false;
  bool enter_bootloader = false;
  uint8_t layer_change = 0xFF;
  bool has_layer_target = false;
  uint8_t layer_target_layer = 0;
  uint8_t layer_target_target = 0;
  uint8_t layer_target_speed = LAYER_SPEED_FULL;
  bool layer_target_has_speed = false;
  bool has_layer_haptic = false;
  uint8_t layer_haptic_layer = 0;
  uint16_t layer_haptic_config = 0;
#if DEBUG_DRIVE
  bool has_debug_gain = false;
  uint8_t debug_gain_index = 0;
  int16_t debug_gain_value = 0;
  bool has_debug_drive = false;
  uint8_t debug_drive_flags = 0;
  uint8_t debug_drive_duty = 0;
#endif

  // Atomically copy all i2c requests in a single critical section
  noInterrupts();

  clear_error = i2c_clear_error_request;
  i2c_clear_error_request = false;

  self_cal = i2c_self_cal_request;
  i2c_self_cal_request = false;

  enter_bootloader = i2c_enter_bootloader_request;
  i2c_enter_bootloader_request = false;

  layer_change = i2c_layer_change_request;
  i2c_layer_change_request = 0xFF;

  // Applied here, with interrupts off, so the request ISR never reads half of it.
  if (i2c_idle_duration_write != 0) {
    // An idle fader went idle with input_last_change_millis at least the old
    // time ago (forced idle sets it exactly that far back). A longer time
    // would make it look recently moved and wake it with no hand on it, so
    // move the mark back by the difference.
    if (get_mode() == Mode::MODE_INPUT_IDLE && i2c_idle_duration_write > idle_duration_ms) {
      input_last_change_millis -= i2c_idle_duration_write - idle_duration_ms;
    }
    idle_duration_ms = i2c_idle_duration_write;
    i2c_idle_duration_write = 0;
  }

  // Applied between moves: a write during a move is kept until the move ends
  // (a later write replaces it), so a move finishes under the profile it
  // started with and the next one starts under the new. Re-planning a move
  // under way from the speed it has would be the nicer answer; it did not
  // fit the flash (about 300 bytes, with under 100 left).
  if (i2c_move_profile_time != 0 && get_mode() != MODE_REMOTE_MOVEMENT_IN_PROGRESS) {
    move_profile_mode = i2c_move_profile_mode;
    move_profile_time_ms = i2c_move_profile_time;
    i2c_move_profile_time = 0;
  }

  if (i2c_layer_target_write.valid) {
    has_layer_target = true;
    layer_target_layer = i2c_layer_target_write.layer;
    layer_target_target = i2c_layer_target_write.target;
    layer_target_speed = i2c_layer_target_write.speed;
    layer_target_has_speed = i2c_layer_target_write.has_speed;
    i2c_layer_target_write.valid = false;
  }

#if DEBUG_DRIVE
  if (i2c_debug_gain_valid) {
    has_debug_gain = true;
    debug_gain_index = i2c_debug_gain_index;
    debug_gain_value = i2c_debug_gain_value;
    i2c_debug_gain_valid = false;
  }
  if (i2c_debug_drive_valid) {
    has_debug_drive = true;
    debug_drive_flags = i2c_debug_drive_flags;
    debug_drive_duty = i2c_debug_drive_duty;
    i2c_debug_drive_valid = false;
  }
#endif

  if (i2c_layer_haptic_write.valid) {
    has_layer_haptic = true;
    layer_haptic_layer = i2c_layer_haptic_write.layer;
    layer_haptic_config = i2c_layer_haptic_write.config;
    i2c_layer_haptic_write.valid = false;
  }

  interrupts();

  // Process all requests outside critical section

  if (enter_bootloader) {
    // Stash the entry token in .noinit RAM and trigger a software reset. The
    // bootloader (which owns the reset vector) sees the software-reset flag plus
    // the token and stays resident. This call never returns.
    enter_bootloader_now();
  }

  if (clear_error) {
    if (get_mode() == MODE_ERROR) {
      set_mode(MODE_INPUT_IDLE);
    }
  }

  if (self_cal) {
    if (get_mode() != MODE_ERROR) {
      motorcal_begin(millis());
      set_mode(MODE_SELF_CALIBRATION);
    }
  }

  if (has_layer_target) {
    if (layer_target_has_speed) {
      layer_speeds[layer_target_layer & 0x07] = layer_target_speed;
    }
    write_layer_target(layer_target_layer, layer_target_target);
  }

  if (layer_change != 0xFF) {
    request_layer_change(layer_change);
  }

  if (has_layer_haptic) {
    write_layer_haptic_config(layer_haptic_layer, layer_haptic_config);
  }

#if DEBUG_DRIVE
  if (has_debug_gain) {
    switch (debug_gain_index) {
      // The x1000 scalings keep their wire format; the law is integer now, so
      // the slope and the deadband land on whole numbers and KV on Q16.
      case DEBUG_GAIN_VREF_SLOPE: move_vref_slope = move_law_slope_from_wire(debug_gain_value); break;
      case DEBUG_GAIN_KV: {
        uint32_t kv_q16 = ((uint32_t)debug_gain_value * 8192UL) / 125UL;  // x1000 -> Q16
        move_law.kv_q16 = (kv_q16 > 16383UL) ? 16383U : (uint16_t)kv_q16;
        break;
      }
      case DEBUG_GAIN_BD_RISING:  move_law.bd[MOTORCAL_RISING] = debug_gain_value; break;
      case DEBUG_GAIN_BD_FALLING: move_law.bd[MOTORCAL_FALLING] = debug_gain_value; break;
      case DEBUG_GAIN_K:
        move_law.inv_k_q16[0] = move_law.inv_k_q16[1] = move_inv_k_q16(debug_gain_value < 2 ? 2 : debug_gain_value);
        break;
      case DEBUG_GAIN_VEL_MIN:    move_law.vel_min = debug_gain_value; break;
      case DEBUG_GAIN_DEADBAND:   move_law.deadband = debug_gain_value / 1000; break;
      case DEBUG_GAIN_RAMP_RATE:  move_ramp_rate = debug_gain_value; break;
      case DEBUG_GAIN_TAKEUP:     move_law.takeup_duty = debug_gain_value; break;
      case DEBUG_GAIN_TAKEUP_RAMP: move_takeup_ramp_rate = debug_gain_value; break;
      // Override the calibration bounds (RAM only, not persisted) so a
      // miscalibrated fader - one whose stored range exceeds its physical
      // travel - can be reproduced on a good unit.
      case DEBUG_GAIN_CALIB_MIN:  input_calib_min = debug_gain_value; break;
      case DEBUG_GAIN_CALIB_MAX:  input_calib_max = debug_gain_value; break;
      case DEBUG_GAIN_TICK_US:
        if (debug_gain_value >= 100 && debug_gain_value <= 5000) {
          control_tick_period_us = debug_gain_value;
        }
        break;
    }
  }

  if (has_debug_drive) {
    if (debug_drive_flags == DEBUG_DRIVE_FLAGS_EXIT) {
      debug_drive_active = false;
      debug_drive_value = 0;
      motor_coast();
      // Hand both pins back to the timer, since the closed-loop paths drive
      // HCMPn directly and assume both compare outputs stay enabled.
      TCA0.SPLIT.CTRLB = (TCA_SPLIT_HCMP1EN_bm | TCA_SPLIT_HCMP2EN_bm);
      set_mode(MODE_INPUT_IDLE);
    } else {
      uint8_t dir = debug_drive_flags & DEBUG_DRIVE_DIR_bm;
      debug_drive_slow_decay = (debug_drive_flags & DEBUG_DRIVE_SLOW_DECAY_bm) != 0;
      debug_drive_value = (dir == DEBUG_DRIVE_DIR_A) ? (int16_t)debug_drive_duty
                        : (dir == DEBUG_DRIVE_DIR_B) ? -(int16_t)debug_drive_duty
                        : 0;
      debug_drive_brake = (dir == DEBUG_DRIVE_DIR_BRAKE);
      // PWM prescaler select, so fast/slow decay can be compared at each carrier
      uint8_t clk = (debug_drive_flags & DEBUG_DRIVE_CLK_bm) >> DEBUG_DRIVE_CLK_bp;
      uint8_t clksel = (clk == 0) ? TCA_SPLIT_CLKSEL_DIV4_gc
                     : (clk == 1) ? TCA_SPLIT_CLKSEL_DIV256_gc
                     : (clk == 2) ? TCA_SPLIT_CLKSEL_DIV2_gc
                                  : TCA_SPLIT_CLKSEL_DIV8_gc;
      TCA0.SPLIT.CTRLA = TCA_SPLIT_ENABLE_bm | clksel;
      debug_drive_active = true;
      debug_drive_last_update = millis();
    }
  }
#endif
}

void loop() {
  // Process any I2C requests that were queued by ISR callbacks
  process_i2c_requests();

  // Applies an injection written just now, and ends one whose time is up by
  // itself, with no host refresh.
  touch_refresh(TOUCH_SENSED_NO_EVENT);

  // ptc_touch latches a failed calibration (timeout or compensation out of
  // range) in state.error and then skips the node for good; its recal request
  // doesn't clear the flag. Seen on 1-2 of 8 boards at power-up, leaving the
  // reference at 0 and touch dead until a power cycle. Retry instead.
  // The first calibration after setup() (pending_calibrate_touch) shares the
  // request, after letting the motor coast so the fader is still.
  if (pending_calibrate_touch || touch_sensor.state.error) {
    if (pending_calibrate_touch) {
      pending_calibrate_touch = false;
      motor_coast();
      delay(10);
    }
    touch_sensor.state.error = 0;
    ptc_node_request_recal(&touch_sensor);
  }
  // Keep the position filter fed from the free-running ADC on every pass, but
  // run the control law on a fixed tick so gains and filter constants have
  // real units instead of being per-loop-iteration.
  adc_drain();
#if DEBUG_DRIVE
  debug_loop_count++;
#endif

  uint32_t now_us = micros();
  if (now_us - last_control_tick_us >= control_tick_period_us) {
    // dt must be the interval since the previous *execution*, not since the
    // scheduled tick time: when the loop can't keep up, the schedule falls
    // behind real time and using it would skew the velocity estimate.
    control_dt_us = now_us - last_control_exec_us;
    last_control_exec_us = now_us;
    last_control_tick_us += control_tick_period_us;
    // If we fell far behind (e.g. a long blocking call), resynchronise rather
    // than running a burst of catch-up ticks.
    if (now_us - last_control_tick_us >= (uint32_t)control_tick_period_us * 4) {
      last_control_tick_us = now_us;
    }
    motor_update();

    // Copy state to i2c_outgoing_state atomically for ISR reads
    noInterrupts();
    i2c_outgoing_state = state;
    interrupts();
  }

  // One millis() read for the rest of the pass (each call is ~10 bytes and an
  // interrupt-off window; the part has no flash to spare).
  uint32_t now_ms = millis();
  ptc_process(now_ms);

  // Straight to the port: digitalWrite() is ~180 bytes of pin lookup for a
  // heartbeat LED on a part with no flash to spare. 16-bit time for the same
  // reason: exact for a period that divides 65536 (the default 512 is), and a
  // one-off phase skip every 65.5 s for any other.
  if ((motor_drive_value != 0) ||
      ((uint16_t)now_ms % DEBUG_LED_BLINK_PERIOD_MS < DEBUG_LED_BLINK_PERIOD_MS / 4)) {
    VPORTB.OUT |= LED_bm;
  } else {
    VPORTB.OUT &= ~LED_bm;
  }

  // A bus with neither line high for WDT_BUS_STUCK_MS is held (the rule and
  // its reasons: wdt_feed.h). Every board on the bus sees it the same way and
  // each frees its own TWI once, the holder among them; the others lose
  // nothing, and all of them count it for REG_RESET_CAUSE.
  if (bus_release_due((uint8_t)now_ms, bus_watch, (VPORTB.IN & I2C_LINES_bm) == I2C_LINES_bm)) {
    twi_release();
    reset_record_bus_released(reset_record);
  }

  // Feed the watchdog once per healthy pass: the loop runs with interrupts
  // on. The bus state plays no part (wdt_feed.h).
  if (wdt_may_feed(SREG & CPU_I_bm)) __builtin_avr_wdr();
}

// One path for every change of the effective touch, sensed or injected, so the
// touch override, the idle time and tap detection see an injected touch exactly
// as they see a finger. Also refreshes STATE_TOUCH_INJECTED when nothing changed.
// sensed: a PTC event (1 detect, 0 release) or TOUCH_SENSED_NO_EVENT.
void touch_refresh(int8_t sensed) {
  uint32_t now = millis();  // one read for the whole edge saves flash
  // Interrupts off: the receive ISR writes touch_sources (REG_DEBUG_TOUCH), and
  // the sensor event, edge and STATE must come from one view of it, or an
  // edge or the haptics block is lost.
  noInterrupts();
  if (sensed >= 0) touch_sensor_event(touch_sources, sensed);
  TouchEdge edge = touch_update(touch_sources, now, (state & STATE_TOUCH_bm) != 0);
  state = touch_state_bits(state, touch_sources);
  interrupts();
  if (edge != TOUCH_EDGE_NONE) touch_state_change_millis = now;  // either edge (one store, flash)
  if (TOUCH_EDGE_DETECT == edge) {
    // Tap detection
    if (tap_state == TAP_NONE) {
      // First tap touch detected
      tap_timestamp = now;
      tap_position_start = ADC1.RES;  // Store raw ADC value (no EWMA latency)
      tap_state = TAP_FIRST_PRESSED;
    } else if (tap_state == TAP_WAITING_FOR_DOUBLE) {
      if (now - tap_timestamp <= DOUBLE_TAP_MAX_INTERVAL &&
          tap_position_delta() <= TAP_MAX_MOVEMENT) {
        tap_timestamp = now;
        tap_state = TAP_SECOND_PRESSED;
      } else {
        // Too slow for double-tap, reset
        reset_tap_detection();
      }
    }
  } else if (TOUCH_EDGE_RELEASE == edge) {
    // Tap detection: validate tap on release
    if (tap_state == TAP_FIRST_PRESSED || tap_state == TAP_SECOND_PRESSED) {
      uint32_t tap_duration = now - tap_timestamp;

      // Validate tap duration and movement
      if (tap_duration <= TAP_MAX_DURATION && tap_position_delta() <= TAP_MAX_MOVEMENT) {
        // Valid tap!
        if (tap_state == TAP_FIRST_PRESSED) {
          // First tap complete, wait for possible double-tap
          tap_timestamp = now;
          tap_state = TAP_WAITING_FOR_DOUBLE;
        } else if (tap_state == TAP_SECOND_PRESSED) {
          // Double-tap complete!

          // // Haptic kick for double-tap confirmation
          // TCA0.SPLIT.HCMP1 = 250;  // Motor direction A
          // TCA0.SPLIT.HCMP2 = 0;
          // delay(6);
          // TCA0.SPLIT.HCMP1 = 0;
          // TCA0.SPLIT.HCMP2 = 250;  // Motor direction B
          // delay(6);
          // TCA0.SPLIT.HCMP1 = 0;    // Stop
          // TCA0.SPLIT.HCMP2 = 0;

          increment_double_tap_nonce();
          reset_tap_detection();

          // Force state to idle after double-tap completion
          set_mode_idle_at(now);
        }
      } else {
        // Invalid tap (too long or too much movement)
        reset_tap_detection();
      }
    }
  }
}

// callback that is called by ptc_process at different points to ease user interaction
void ptc_event_callback(const ptc_cb_event_t eventType, cap_sensor_t* node) {
  if (PTC_CB_EVENT_TOUCH_DETECT == eventType || PTC_CB_EVENT_TOUCH_RELEASE == eventType) {
    touch_refresh(PTC_CB_EVENT_TOUCH_DETECT == eventType);
  } else if (PTC_CB_EVENT_CONV_SELF_CMPL == eventType) {
    // Do more complex things here
  } else if (PTC_CB_EVENT_CONV_CALIB & eventType) {
    // Increment recalibration counter on successful calibration
    if (eventType == PTC_CB_EVENT_CONV_CALIB) {
      touch_recal_count++;
    }
    // if (PTC_CB_EVENT_ERR_CALIB_LOW == eventType) {
    //   MySerial.print("Calib error, Cc too low.");
    // } else if (PTC_CB_EVENT_ERR_CALIB_HIGH == eventType) {
    //   MySerial.print("Calib error, Cc too high.");
    // } else if (PTC_CB_EVENT_ERR_CALIB_TO == eventType) {
    //   MySerial.print("Calib error, calculation timeout.");
    // } else {
    //   MySerial.print("Calib Successful.");
    // }
    // MySerial.print(" Node: ");
    // MySerial.println(ptc_get_node_id(node));
  }
}
