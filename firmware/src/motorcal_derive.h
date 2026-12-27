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

// What apply_motor_calibration() (motor_cal.cpp) derives from the measured
// Stribeck jump: the velocity floor and the on-target window ("What is
// derived" in ABOUT_MOTOR_CONTROL.md). Kept apart from motor_cal.cpp so a host
// build can check them (test_motorcal_derive).

#pragma once

#include <stdint.h>

// Bounds on the derived velocity floor (1.25x the Stribeck jump).
#define MOTORCAL_VEL_MIN_LO (200)
#define MOTORCAL_VEL_MIN_HI (1500)

// Time from the carriage reaching the deadband to actually stopping -
// reaction + detection + coast, not coast alone (see ABOUT_MOTOR_CONTROL.md).
#define MOTORCAL_STOP_TIME_MS (15)       // ms
// Bounds on the derived on-target window. Both are 8, so every unit gets 8: up
// to 1.13 the upper one was 20, and a quick unit could end a move 5 of the 255
// position counts off. A unit that cannot stop within 8 shows it as dithering
// or as moves that run into the timeout; build with a larger
// MOTORCAL_DEADBAND_HI for it. See "The mechanism sets the minimum deadband"
// in ABOUT_MOTOR_CONTROL.md.
#define MOTORCAL_DEADBAND_LO (8)         // ADC counts
#ifndef MOTORCAL_DEADBAND_HI
#define MOTORCAL_DEADBAND_HI (8)
#endif

// The slowest speed the control law asks for, ADC counts/s: 1.25x the jump,
// for margin above the floor.
static inline uint16_t motorcal_vel_min(uint16_t vjump) {
  uint16_t vel_min = vjump + vjump / 4;
  if (vel_min < MOTORCAL_VEL_MIN_LO) vel_min = MOTORCAL_VEL_MIN_LO;
  if (vel_min > MOTORCAL_VEL_MIN_HI) vel_min = MOTORCAL_VEL_MIN_HI;
  return vel_min;
}

// The on-target window for that floor, ADC counts.
static inline uint16_t motorcal_deadband(uint16_t vel_min) {
  uint16_t deadband = (uint16_t)(((uint32_t)vel_min * MOTORCAL_STOP_TIME_MS + 500) / 1000);
  if (deadband < MOTORCAL_DEADBAND_LO) deadband = MOTORCAL_DEADBAND_LO;
  if (deadband > MOTORCAL_DEADBAND_HI) deadband = MOTORCAL_DEADBAND_HI;
  return deadband;
}
