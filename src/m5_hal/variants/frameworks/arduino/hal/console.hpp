// SPDX-License-Identifier: MIT
#ifndef M5_HAL_VARIANTS_FRAMEWORKS_ARDUINO_HAL_CONSOLE_HPP_
#define M5_HAL_VARIANTS_FRAMEWORKS_ARDUINO_HAL_CONSOLE_HPP_

#include <Arduino.h>

#include "../../../../hal/v2/console.hpp"

namespace m5::hal::v2::console {

/*! @brief Enable console output through a borrowed, initialized Arduino Print object. */
void setOutput(Print& output);

}  // namespace m5::hal::v2::console
#endif
