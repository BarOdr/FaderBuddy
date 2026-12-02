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

// Plausibility of one characterisation run (motor_cal.cpp, "The
// measurement" in ABOUT_MOTOR_CONTROL.md). A run outside these bounds is
// taken as a broken measurement, not a strange fader, and discards the whole
// characterisation. Kept apart from motor_cal.cpp so a host build can check
// the bounds against units measured in the field (test_motorcal_plausible).

#pragma once

#include <stdint.h>

#define MOTORCAL_BD_MIN (10)
#define MOTORCAL_BD_MAX (180)
#define MOTORCAL_K_MIN (8)
#define MOTORCAL_K_MAX (150)
#define MOTORCAL_VJUMP_MIN (100)
#define MOTORCAL_VJUMP_MAX (4000)

static inline bool motorcal_run_plausible(int16_t bd, int16_t k, int16_t vjump) {
  return bd >= MOTORCAL_BD_MIN && bd <= MOTORCAL_BD_MAX &&
         k >= MOTORCAL_K_MIN && k <= MOTORCAL_K_MAX &&
         vjump >= MOTORCAL_VJUMP_MIN && vjump <= MOTORCAL_VJUMP_MAX;
}
