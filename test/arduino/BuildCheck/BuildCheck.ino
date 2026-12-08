// SPDX-License-Identifier: MIT
// Arduino IDE / arduino-cli wrapper for the canonical public API compile
// fixture. CI compiles this one sketch across a sampled chip set instead of
// compiling every HowToUse example on every chip.
#include <Arduino.h>

#include <M5HAL_v2.hpp>

// The sketch is copied into the build tree by arduino-cli, so a relative path
// cannot reach the repository. The CI passes -I<repo root> instead.
#include "test/v2/build_check/BuildTest.cpp"
