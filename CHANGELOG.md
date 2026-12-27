# Changelog

FaderBuddy has three pieces that version independently: the **hardware**, the
**fader firmware** (ATtiny1616), and the **ESPHome component** that drives it
from a host. They are deliberately decoupled - a fader in the field can be
running older firmware than the host talking to it - so this file records what
each release changed and which combinations work together.

Separately, the **I2C protocol version** (reported at `REG_VERSION`) describes
the wire format of the register map. It is bumped only when the layout of an
existing register changes, never for additive features that an older host can
simply not use. Hosts should feature-detect on the firmware version rather than
the protocol version; see `firmware/src/shared/i2c_data.h`.

## Compatibility

Any firmware works with any component 0.2.0 or later - a component newer than
the firmware just logs a warning and skips features the firmware can't do
(e.g. move speed, motor characterisation). Component 0.1.0 needs the fader's
protocol version to match exactly, so it won't start against a future
firmware that bumps the protocol.

Firmware 1.0 predates `REG_FW_VERSION` and reports no version at all; hosts
that check it will read `0xFFFF` and should treat that as firmware 1.0.

---

## Hardware

### v1

All boards built to date - all are essentially identical, with minor changes
for production purposes.

- **v1.3.2** - tunes panelization parameters for bulk ordering
- **v1.3.1** - adds a panelized gerber/BOM/CPL export for
  ordering 10 boards per panel. Only board change is two vias moved 0.75mm
  for mousebite clearance.
- **v1.3** - design files migrated to KiCad 10 (from 8); back silkscreen
  updated to say "FaderBuddy" instead of "motor fader".
- **v1.2** - fixed the JLCPCB BOM part number for the microcontroller, which
  had pointed at the ATtiny816 (1 ADC) instead of the ATtiny1616 (2 ADCs) this
  design needs.
- **v1.1 and earlier** (v0.1-v1.0) - initial bring-up; error in JLC part numbers.

---

## Firmware (ATtiny1616)

### Unreleased

- **Firmware 1.14: a move counts as arrived within 8 ADC counts on every
  unit.** The characterisation derived this window per unit, from 8 to 20
  counts; 20 is 5 of the 255 position counts, so quick units could stop
  visibly short. The upper bound is now 8 too. It is derived at every start
  from the stored motor data, so no new calibration is needed, and going back
  to 1.13 brings the old window back. The haptics use the same window: on a
  unit that had a wider one, notches and detents hold closer to their centre.
  A unit that cannot stop within 8 counts dithers or runs into the move
  timeout; for that `MOTORCAL_DEADBAND_HI` can be raised at build time. The
  rule is in `firmware/src/motorcal_derive.h` with host tests
  (`test_motorcal_derive`). Not yet tried on hardware.
- **Firmware 1.13: `HAPTIC_TICKS` (mode 6), an informational tick under the
  hand.** Up to four `REG_LAYER_NOTCHES` positions (count field 1-4) are
  ticks: each time the hand moves the fader across one, one short pulse
  (8 ms of time, drive from the strength field, capped at 180) against the
  motion, then the fader coasts. No pull toward a tick, no hold on one, and no
  force at all once the hand is off; the width field is ignored. A crossing
  counts once the fader is 3 counts (0-255 scale) past the tick, so a hand
  resting on one feels it once. One crossing by the hand gives at most one
  pulse, whatever the pulse does to the cap: for 50 ms after a pulse (the
  pulse and a settle) a crossing fires nothing, and after that the same tick
  crossed the same way again fires nothing either, because that is the cap
  the pulse threw back coming forward again; the hand really going back
  across the tick, and forward again, feels both. A one-pass touch dropout, a
  position write (`REG_LAYER_NOTCHES`) or a config write re-anchors and stops
  the drive but keeps the 50 ms and what was already told; a mode change
  (a remote move, the idle time) forgets what was told. A tick moved under a
  held fader fires nothing. A fader taken exactly on a tick feels it again
  once it has been 3 counts clear of it. A tick at 0 or 255 never fires (the
  end stop already tells the hand). Hosts gate on `FW_VERSION_HAPTIC_TICKS`
  (0x010D); older firmware stores mode 6 and coasts, no protocol bump. Pure
  logic in `firmware/src/haptic_tick.h` (`haptic_tick_step()`; its header
  states the rule as states, transitions and four invariants) with host
  tests (`test_haptic_ticks`, `test_haptic_tick_step`, the latter with
  scripted sweeps of the invariants under a cap model with throw-back, touch
  dropouts, writes and stalls). Written for Entity's CLOUD+ strip. Fits by
  local changes with the same behaviour (one copy of the "idle as of now"
  exit, one touch-edge timestamp store, a buffered notch read, unsigned
  divisions for the strength cap and the characterisation's `k`, the active
  haptic config held in 16 bits as every config is, the mode shifted into
  `state` as a byte, the ticks' state reached through a register pointer):
  14 832 of 14 846 bytes usable in `fb_app_only`. Pulse length, window, cap
  and hysteresis still to be tuned on hardware.
- **Firmware 1.12: the characterisation accepts `k` up to 150 (was 90).**
  The bound was set on the reference unit (`k` 29) with room to spare, but
  quick, light faders measure far higher: on a 24-fader build (Entity's
  machine 24, 2026-12-02) healthy units characterised at `k` 83-90, one of
  them exactly 90 after two failed attempts, and a free-running unit about
  15 % faster than its neighbours failed every run and stayed
  uncharacterised; under 1.12 it characterised at once with `k` 93 (falling).
  150 is a margin, not a physical limit: a unit that quick would run out of
  travel on a 60 mm fader during the dwells, so the edge abort stops it
  first, and the bound remains a guard against a glitched fit. Nothing else changes: `apply_motor_calibration()` already clamps the
  averaged `k` to the same bound, and every gain product stays in range for
  smaller `1/k`. The per-run check moved to `firmware/src/motorcal_plausible.h`
  with host tests (`test_motorcal_plausible`). Same size as 1.11 (14 844 of
  14 846 bytes usable in `fb_app_only`).
- **Firmware 1.11: a held bus is released, not reset.** Replaces the 1.10
  rule under which a bus with neither line high for 100 ms made every board
  stop feeding the watchdog and reset about 1 s later (RAM state lost, touch
  recalibrated to whatever rested on the cap, host configuration to resend).
  Now each `loop()` pass feeds the watchdog whenever interrupts are on, and a
  bus seen held for 100 ms frees this board's TWI instead (`twi_release()`:
  slave disabled and enabled again, pending flags cleared, address kept),
  which drops a clock stretch or a slave transmitter left driving SDA low.
  Once per hold: the bus must be seen idle again before another release, so
  a line held by someone else is not "released" ten times a second. Every
  board on the bus does the same, the holder among them; the others lose
  nothing. RAM state, calibration and the touch reference are kept, and the
  host has nothing to resend. The watchdog now fires only for a stopped CPU
  or loop. The rules are pure functions in `firmware/src/wdt_feed.h` with
  host tests (`test_wdt_feed`); the bus watch keeps the low 8 bits of
  `millis()`.
- **`REG_RESET_CAUSE` is 3 bytes: `[cause, restarts, bus_releases]`.** The
  new byte counts this board's held-bus releases since the last cold start,
  saturating at 255, kept across unexpected restarts and bootloader handoffs
  like `restarts`. A 2-byte read works as before; a 3-byte read from 1.10
  returns 0xFF as the third byte. `FW_VERSION_BUS_RELEASE` (0x010B) marks
  the first version with the byte. After an I2C update from 1.10 (which never
  wrote the byte) the handoff keeps the record, so the byte is RAM noise until
  the next power cycle; from 1.9 or older the start reads as cold and zeroes
  it. The host's transaction timeout must stay under the 100 ms threshold
  (the Surface uses about 50 ms); a read cut short by a release can make the
  next read answer 0xFF bytes once (Wire's stale `RXACK` mask), documented in
  ABOUT_I2C_BOOTLOADER.md.
- One `millis()` read per `loop()` pass (shared by the touch library, the
  heartbeat LED and the bus watch), the two touch recalibration requests
  merged, saturating counters written in a 6-byte-smaller form, and the dead
  initialiser of `control_dt_us` dropped (it is written on every tick before
  it is read): together 54 bytes, so the 1.11 application fits `fb_app_only`
  with 0 bytes to spare (14 846 of 14 846 usable; 1.10 had 12 free). The
  heartbeat LED phase is computed on 16-bit time: exact for the default
  512 ms period, a one-off phase skip every 65.5 s for a period that does not
  divide 65536.
- Skipped: restoring the PTC calibration (compensation and reference) from
  `.noinit` after a watchdog reset instead of recalibrating. It needs about
  60 bytes of flash the image no longer has; with a held bus no longer
  resetting the chip, a watchdog reset is a real hang and recalibrating is the
  right thing to do there anyway.

- **Firmware 1.10: hardware watchdog and reset cause.** The application now
  runs under the AVR watchdog (about 1.0 s, `WDT_PERIOD_1KCLK_gc`), enabled at
  the end of `setup()` and fed only at the end of a healthy `loop()` pass. The
  longest legitimate pass (the 17-byte calibration EEPROM write at the end of
  self-calibration, under 100 ms) is far inside it. The watchdog fuse stays 0,
  so every reset (including the software reset into the I2C bootloader) turns
  the watchdog off: the bootloader never runs under it and cannot reset-loop;
  after an update the bootloader jumps to the application, which enables it
  again. The loop also stops feeding the watchdog when the I2C bus (PB0/PB1)
  has not been idle (both lines high) for 100 ms, so a board left holding SDA
  or SCL low resets itself and releases the bus; every board that sees the
  held bus resets too. After a watchdog reset the motor coasts (TCA0 compares
  0, INPUT_IDLE), calibration loads from EEPROM, touch recalibrates, and the
  host must resend its configuration (layers, speed, haptics, profile).
- **`REG_RESET_CAUSE` (0x16, R, 2 bytes):** `[cause, restarts]`, cause 0 cold
  start, 1 handoff from the bootloader (after `REG_ENTER_BOOTLOADER`), 2
  unexpected restart (watchdog, or any reset without a handoff: a UPDI flash
  or a brown-out with RAM kept also shows as 2); restarts counts unexpected
  starts since the last cold one, saturating at 255. Kept in `.noinit` RAM
  because the bootloader clears `RSTCTRL.RSTFR` before the application runs. The
  record's `.noinit` section is pinned at 0x3C00 for every application build,
  so it does not move between versions. `restarts` never resets until power
  is cut: hosts should act on a change, not on the value.
- The watchdog is fed only while interrupts are globally on, so a loop left
  running with interrupts off (frozen `millis()`, TWI never served) still
  resets. The feed rule lives in `firmware/src/wdt_feed.h` with host tests.
- The watchdog relies on `FUSE.WDTCFG` = 0 (documented in
  ABOUT_I2C_BOOTLOADER.md); never set that fuse.
- Removed the dead `Wire.available()` drain loops in `onI2cReceive`
  (megaTinyCore empties the buffer at every START and STOP); 86 bytes freed.
- `esphome/components/fader_buddy/i2c_data.h` re-synced with the canonical
  header (it had drifted in comments).

- **Firmware 1.9: smooth motion.** A remote move takes off and cruises
  exactly as before (full drive, the quickest the mechanism moves) and
  decelerates only at the end: a brake planned inside the control loop from
  the carriage's measured speed brings the velocity reference down a
  constant-deceleration curve to the Stribeck floor just short of the
  deadband, with the velocity gain doubled while it brakes
  (`firmware/src/move_brake.h`, "Smooth motion" in
  `firmware/ABOUT_MOTOR_CONTROL.md`); the velocity loop, the feedforward, the
  stall escape, the take-up ceiling, the deadband, the timeouts and the
  haptics are unchanged. `REG_MOVE_PROFILE` (0x15, R/W, `[mode, time_hi,
  time_lo]`) selects `MOVE_PROFILE_SMOOTH` (1, the default) with a brake time
  of 50-2000 ms (120 by default: full travel in about 0.25 s, the last half
  of it braking), or `MOVE_PROFILE_FAST` (0), the move of 1.8; it takes
  effect at the next move (a write during a move is kept until it ends) and
  is not stored, so a host that wants another setting writes it after every
  reset (gate on `FW_VERSION_MOVE_PROFILE`). The `LAYER_TARGET` speed byte
  still caps a move in both profiles; 3- and 4-byte hosts work unchanged and
  get smooth moves without doing anything. Firmware without the register
  reads back 0xFF bytes. Flash: the app is 14808 B of 14846 (13696 before).
  Accepted on the bench (2026-11-07, board 0: overshoot 2-5 counts, no
  bounce) and running on all eight boards; a first design, a velocity
  triangle over the whole move (`move_profile.h`, still in the tree with its
  tests), bounced on the bench and was replaced before release.
- The remote-movement control law, its position and velocity filters and its
  ramps run in fixed point (`firmware/src/move_law.h`) instead of float. The
  law is unchanged: host tests hold it against the float version over sweeps
  of the inputs, and it stays within 1 duty of it (position within 0.013 ADC
  counts, velocity within 4.5 counts/s). This frees the avr-libc soft float:
  the app is 13696 B (14822 -> 13696), 1150 B below the 14846 B limit. No
  register or version change; in DEBUG_DRIVE builds `REG_DEBUG_GAINS` keeps
  its wire scaling but the slope and the deadband land on whole numbers.
- `REG_IDLE_DURATION` (0x13) sets how long a fader must be still, with its
  touch released, before it goes idle and accepts position writes again. It
  was a fixed second; a host can now choose 100-5000 ms. The default is still
  1000 ms and the value is not stored, so a host that wants another one writes
  it after every reset. Firmware without the register reads back 0xFFFF.
- Touch sensing recovers from a failed PTC calibration instead of staying dead
  until a power cycle.
- `REG_DEBUG_TOUCH` (0xF3) makes the fader behave as if a hand were on it, for
  automated tests: a write holds the touch for up to 2000 ms (0 releases), the
  hold ends by itself without a refresh, and a read returns the time left.
  STATE bit 30 is set while a hold is active. It can stop a motor but never
  start one: once an injection touched the fader with no hand, haptics stay off
  until the fader goes idle or a real hand touches it. In every build. Firmware without the register reads back 0xFFFF.
- A haptic pull fades in over 16 ADC counts past the deadband instead of
  stepping from nothing to breakaway drive at its edge. A finger resting on a
  detent kept nudging the fader across that edge and the motor kicked back each
  time, so the fader trembled under the hand. The detent's held force further
  out is unchanged; a released fader may settle up to about 20 counts off the
  detent's centre.
- New haptic mode `HAPTIC_CENTRE_NOTCH` (3): a light pull toward the
  calibrated midpoint only within a window around it, free outside, for a
  continuous control that needs a clear but not sticky centre. The detent
  count field is the window's half-width in units of 8 ADC counts (1-15; 0 is
  rejected), 6 recommended. The drive fades in past the deadband and out over
  the window's outer 16 counts, so the edge does not kick. Firmware version
  1.6 (`FW_VERSION_CENTRE_NOTCH`). With the default deadband a width of 4 or
  less never reaches full strength, 5 reaches it at a single count and 1 never
  pulls. The window starts after each fader's calibrated deadband (8-20
  counts), so faders can feel slightly different. Older firmware coasts on mode 3, so the
  protocol version is unchanged.
- New haptic mode `HAPTIC_STEP_NOTCHES` (4), for stepped controls (an enum,
  a switch): `count` (2-10) steps placed as `HAPTIC_DETENTS` places them,
  but while the fader is touched it pulls only within a notch around the
  nearest step and is free between steps; untouched (50 ms after a release,
  so a touch glitch does not kick, until the idle timeout) it pulls to the nearest step from anywhere, so a fader let
  go between two steps settles on the nearer one. The notch half-width is the
  new `HAPTIC_NOTCH_WIDTH` field (bits 10-13, units of 8 ADC counts, 1-15; 0
  is rejected, as are fewer than 2 or more than 10 steps). Firmware version
  1.7 (`FW_VERSION_STEP_NOTCHES`); older firmware coasts on mode 4, so the
  protocol version is unchanged.
- New haptic mode `HAPTIC_PLACED_NOTCHES` (5), for a continuous control with
  places worth finding by feel: 1-4 notches at given positions, from the new
  layer-addressed register `REG_LAYER_NOTCHES` (0x14, four bytes on the scale
  of `REG_LAYER_TARGET`; write them before the config). The pull acts only
  while the fader is touched, within the `HAPTIC_NOTCH_WIDTH` half-width of the
  nearest notch; released it applies no force at all, so a fader let go stays
  where it is and its value does not change. A count outside 1-4 or a width of
  0 is rejected. Firmware version 1.8 (`FW_VERSION_PLACED_NOTCHES`); older
  firmware coasts on mode 5, so the protocol version is unchanged.
  The room came from folding the repeated position conversions into two
  functions, sharing the layer-addressed I2C decoding and dropping startup
  assignments of what the startup code already zeroes: the app is 14792 B
  (14656 -> 14792), 54 B below the 14846 B limit.
- The application links with relaxation (`-Wl,--relax`, as megaTinyCore's
  own build does) to make room: relaxation saves about 290 bytes, so with
  mode 4 and its release guard the app is about 188 bytes smaller than in
  1.6 (14844 -> 14656 B); the vector table layout is
  unchanged.

### 1.5

- Haptics (detents and magnetic ends) now run through the same control law as
  remote moves - position loop, plant-model feedforward and velocity loop -
  instead of a separate proportional controller. A released fader decelerates
  into its detent rather than overshooting and oscillating around it, and
  per-unit motor characterisation now applies to haptics too.
- Haptics switched from fast- to slow-decay drive to match the plant model, so
  the strength scale was remapped: the cap now runs from 110 duty (strength 0)
  to full (strength 7). The feel of each strength level has changed.

### 1.4

- Version bump only, for testing a firmware update.

### 1.3

- Firmware can be updated over I2C. A bootloader in the ATtiny1616's boot
  section receives the new application image, and `REG_ENTER_BOOTLOADER` (0x10)
  asks a running application to reboot into it. Installing the bootloader is a
  one-time UPDI flash, so boards already in the field need one more visit with a
  programmer before they can be updated in-band. See ABOUT_I2C_BOOTLOADER.md.
- Grounding test point TP5 across a reset holds the board in its bootloader,
  recovering a board whose application does not run or does not answer the bus.
- Fixed the bootloader decoding the three I2C address jumpers in the reverse
  order from the application. The board nets are `PC0 = A2`, `PC1 = A1`,
  `PC2 = A0`, so reversing them swaps address offsets 1<->4 and 3<->6 while
  leaving 0, 2, 5 and 7 correct. A board on one of the affected settings
  answered on a different address the moment it dropped into its bootloader,
  so a host would find nothing at the configured address and could not update
  it. Bootloaders already flashed keep the old decode - see below.
- The bootloader runs the main clock at its full 20 MHz. It had been leaving
  the reset default in place - OSC20M divided by 6, so 3.33 MHz - which put the
  TWI slave's 10x f_CLK_PER/f_SCL requirement at a 333 kHz ceiling. A host on a
  400 kHz bus was therefore out of spec whenever a fader was in its bootloader,
  showing up as intermittent NAKs and dropped frames during exactly the
  operation that needed to work. Since the bootloader is not field-updatable,
  boards already carrying one keep the old behaviour; run them at 100 kHz (or
  reflash the bootloader over UPDI) if updates over I2C prove flaky.

### 1.2 - unreleased

- Remote movement now uses cascade control (position loop sets a velocity
  reference, an inner loop realises it) with a friction feedforward derived
  from the plant model rather than a fixed duty. See
  `firmware/ABOUT_MOTOR_CONTROL.md` for why.
- Self-calibration now also characterises the motor (per-direction breakaway
  duty, speed/duty slope) and derives the feedforward, take-up ceiling, and
  on-target deadband from it, so tuning holds across faders with different
  friction or torque.
- New `REG_MOTOR_CAL` (0x12), reporting those measurements. Read-only and
  diagnostic.
- Calibration EEPROM format changed - the first boot after updating falls
  back to default endpoints until self-calibration is re-run.
- Self-calibration now returns the fader to the active layer's position using
  the newly measured endpoints. It previously re-used a target derived from the
  bounds it had just replaced, so the fader settled slightly off.
- The position nonce in `STATE` is now actually incremented on local input. It
  had no producer, so a user move that ended on the same 8-bit position as it
  started was invisible to the host.
- The backlash take-up ceiling is re-armed on a direction reversal rather than
  on every `LAYER_TARGET` write. A host streaming position updates previously
  held the fader at the take-up duty - roughly half speed - for the whole
  gesture.
- Detent haptics no longer pull toward the top of travel when the fader is
  below the calibrated minimum (reachable with a stale calibration).
- Fixed the hysteresis window being half-width when a move ended at the very top
  of travel, which made a fader parked there twice as likely to report spurious
  user input.

### 1.1 - unreleased

- Rewritten remote-movement control: PD on position with a per-direction
  friction feedforward, a stiction ramp, and a backlash take-up ramp. Moves are
  quieter and no longer overshoot. See `firmware/ABOUT_MOTOR_CONTROL.md`.
- `LAYER_TARGET` (0x0E) accepts an optional 4th byte setting move speed
  (0-255, 255 = full speed). Three-byte writes are unchanged, so this is
  backwards compatible.
- New `REG_FW_VERSION` (0x11), reporting a packed `(major << 8) | minor`.
  This is the first firmware that reports a version.
- Debug-only registers moved from 0x10-0x12 to 0xF0-0xF2, so production
  registers can keep growing from 0x10.
- On a movement timeout, a fader that is essentially in position now goes idle
  quietly instead of latching `MODE_ERROR`.

### 1.0

The last unversioned firmware - everything released before `REG_FW_VERSION`
existed. Protocol v5: firmware-managed layers, 16-bit haptic config, and the
layer-addressed registers.

---

## ESPHome component

### 0.5.0 - in development / unreleased

- **Breaking:** `text_sensor: platform: fader_buddy`, deprecated since 0.3.0,
  is removed. A config still using it fails validation with instructions:
  delete the `text_sensor:` block and move any `name:`/`icon:` onto the hub's
  `serial_number:` key.
- Installing firmware on several faders at once (e.g. Home Assistant's
  **Update all**) now updates each in turn, instead of refusing all but the
  first. A waiting fader shows as installing in Home Assistant and
  **Update pending** on its Status sensor. `fader_buddy.update_firmware` waits
  the same way, and its `on_firmware_update_result` fires when the update
  actually finishes.
- Packages firmware v1.5
- The Status sensor now shows self-calibration progress and its result -
  succeeded, failed (no travel found), or incomplete (endpoints found but the
  motor measurement was discarded, leaving default motor tuning) - so a run can
  be checked from Home Assistant without the logs. A fader whose motor has
  never been calibrated says so at startup.

### 0.4.0

- Firmware updates now use Home Assistant's standard update entity instead of
  the **Firmware Update** button, with an install button and progress bar.
  `firmware_update:` now configures this entity.
- The newest known fader firmware is packaged by default, so HA offers an update
  for any fader on older firmware with no extra yaml. `firmware: none` opts out.
  The first build needs network access to download the image.
- **Breaking:** the **Firmware Version** text sensor is replaced by a **Status**
  sensor, which also shows update progress and errors. Replace
  `firmware_version:` with `status:` in your config.
- Faders too old to update over I2C (firmware before 1.3) now show as out of
  date, and the Status sensor says they need a UPDI reflash.
- A fader that doesn't answer at boot is re-probed until it does, instead of
  being given up on after ~30 seconds (or immediately, with no firmware image).
- Lambda API: `request_firmware_update()` is renamed `start_firmware_update()`.

### 0.3.0

- The hub now creates its own diagnostic text sensors - serial number and
  firmware version - so a bare `fader_buddy:` block reports what it is with no
  entity yaml at all. Names default to `<hub id> Serial Number` / `<hub id>
  Firmware Version`; override `name:`, or set `internal: true` /
  `disabled_by_default: true`, on the hub's `serial_number:` /
  `firmware_version:` key. Firmware version had no sensor before, only a log
  line.
- The hub also creates a **Self Calibration** button, so a fader can be
  recalibrated from Home Assistant without writing an automation around the
  `fader_buddy.run_self_calibration` action. `entity_category: config`, since
  pressing it drives the carriage to both ends for several seconds - HA files
  it with the device's settings rather than its controls. Rename it with
  `self_calibration: {name: ...}`, or hide it with `internal: true`.
- Faders can be updated over I2C, with no UPDI programmer. Point a fader at a
  released image with `firmware: "1.3"` (fetched from its GitHub release and
  pinned by sha256) or at a local build with `firmware_image:`, then install it
  with the `fader_buddy.update_firmware` action or the auto-created **Firmware
  Update** button. Updates are never automatic, and the button is only created
  when an image is configured. The outcome arrives on
  `on_firmware_update_result`. See ABOUT_ESPHOME_INTEGRATION.md.
- The firmware version text sensor reports update progress while one runs, and
  is re-read afterwards along with the serial number.
- **Deprecated:** `text_sensor: platform: fader_buddy`, to be removed in 0.5.0.
  It still works and still wins over the hub's own serial number sensor, so
  there are never two, but it now logs a deprecation warning. To migrate,
  delete the `text_sensor:` block and move any `name:`/`icon:` onto the hub's
  `serial_number:` key.
- Fixed `remote_move_to` at speed 255 re-using the previous speed limit. Full
  speed was sent as a 3-byte write, which leaves the layer's stored speed
  alone, so a move after any slower one silently kept the old limit. The speed
  byte is now sent on every move when the firmware supports it.
- Reads `REG_MOTOR_CAL` at startup and logs what the fader measured about its
  motor, or a note that it hasn't been characterised yet. Diagnostic only.
- Reports the fader's mode changes, which previously went unlogged entirely:
  self-calibration starting and finishing (re-reading `REG_MOTOR_CAL` on
  completion, so the run's own measurements are logged rather than the ones
  read at startup), and a warning whenever the fader latches `MODE_ERROR` -
  including a failed endpoint sweep, which was silent.
- The startup version probe is retried before giving up, and a fader with a
  configured firmware image that still doesn't answer no longer fails the
  component. Previously one NAK at boot - a fader still coming out of reset, a
  bus still settling behind a chain of them - marked the hub failed for the
  whole boot: both text sensors stayed Unknown and, because ESPHome runs
  neither `loop()` nor `update()` on a failed component, the firmware update
  that could have recovered it was refused and could not have run anyway. Such
  a fader is now re-probed on a doubling backoff - about 1, 3, 7, 15 and 31
  seconds after boot - and initializes itself whenever it turns up, and the
  **Firmware Update** button stays available for one that is wedged rather than
  absent. The backoff is bounded deliberately: a fader still silent after half
  a minute is absent rather than slow, and probing it once per poll forever
  would take the bus away from the faders that are working. A fader reporting a protocol older
  than v5 still fails the component: that firmware predates I2C bootloader
  entry (firmware 1.3), so UPDI really is the only way back, and the log now
  says so.
- Dropped the persistent failed-update attempt counter and its
  `max_update_attempts:` option. It existed to stop an automatic updater
  looping on a fader that never takes the image, and updates are manual only -
  a human pressing a button is already the stop. A failed update is reported
  and forgotten; press the button again to retry.

### 0.2.0

- `fader_buddy.remote_move_to` takes `speed:` (0-255), and `layer_haptics`
  takes `default_speed:` for moves that don't name one.
- Reads and logs the fader's firmware version at startup, and warns instead
  of silently doing nothing when a config asks for a move speed the fader's
  firmware can't honour (the move runs at full speed instead).
- Accepts a fader reporting a newer protocol version, warning instead of
  failing to start. Only an older protocol is still treated as incompatible.

### 0.1.0

The last unversioned component - everything before this file existed. Layer
management, haptic config, rate-limited triggers, the serial number text
sensor, and position/touch/double-tap handling.
