// SPDX-License-Identifier: MIT
//
// Platform-independent display entry header.
// Selects the highest-throughput backend available on the current platform
// while exposing an identical `SpiDisplay::begin(spi::BusHandle, SpiPanelConfig)`
// interface across ESP-IDF (`esp_lcd`) and non-ESP-IDF MCUs (`PortableSpiDisplay`).
#ifndef LHAL_V2_HAL_DISPLAY_DISPLAY_HPP_
#define LHAL_V2_HAL_DISPLAY_DISPLAY_HPP_

#include "framebuffer.hpp"
#include "spi_display.hpp"
#include "spi_panel_config.hpp"

#if defined(ESP_PLATFORM) && !defined(LHAL_V2_DISABLE_ESP_LCD)
#include "../../variants/frameworks/espidf/hal/display/esp_lcd_spi_display.hpp"
#endif

namespace lhal::v2::display {

#if defined(LHAL_V2_HAS_ESP_LCD_SPI_PANEL) && !defined(LHAL_V2_DISABLE_ESP_LCD)
/// Platform-default SPI display (ESP-IDF `esp_lcd` sharing `spi::BusHandle`).
using SpiDisplay = lhal::v2::variants::frameworks::espidf::display::EspLcdSpiDisplay;
#else
/// Platform-default SPI display (portable `lhal::v2::spi::MasterAccessor`).
using SpiDisplay = PortableSpiDisplay;
#endif

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_DISPLAY_HPP_
