// SPDX-License-Identifier: MIT
//
// Platform-independent SPI display device configuration.
// Separate from SPI bus configuration (`lhal::v2::spi::BusConfig`) so a single
// `lhal::v2::spi::BusHandle` can be shared across a display and other SPI
// peripherals (SD card, sensors, etc.).
#ifndef LHAL_V2_HAL_DISPLAY_SPI_PANEL_CONFIG_HPP_
#define LHAL_V2_HAL_DISPLAY_SPI_PANEL_CONFIG_HPP_

#include "../../../../lhal_if/v2/image/display.hpp"
#include "../gpio/group.hpp"
#include "../memory/allocator.hpp"
#include "../types.hpp"

#include <cstddef>
#include <cstdint>

namespace lhal::v2::display {

/// Device-level configuration for a command-mode SPI LCD panel (MIPI DCS /
/// ST7789 / ILI9342C / ILI9341 compatible).
///
/// The SPI bus itself (SCLK/MOSI/MISO) is configured and acquired separately via
/// `Hal::SPI.acquire(spi::BusConfig)` and passed to `begin(bus, cfg)`.
struct SpiPanelConfig {
    types::gpio_number_t pin_cs  = -1;  ///< Chip select GPIO (-1 if tied low / external)
    types::gpio_number_t pin_dc  = -1;  ///< Data/Command GPIO (required)
    types::gpio_number_t pin_rst = -1;  ///< Hardware reset GPIO (-1 if unused)
    types::gpio_number_t pin_bl  = -1;  ///< Backlight enable GPIO (-1 if unused)

    uint32_t freq_hz = 40000000u;  ///< SPI clock frequency in Hz
    uint8_t spi_mode = 0u;         ///< SPI mode (0..3)

    uint16_t width                          = 0u;                                   ///< Physical panel width in pixels
    uint16_t height                         = 0u;                                   ///< Physical panel height in pixels
    uint16_t offset_x                       = 0u;                                   ///< Panel GRAM column offset
    uint16_t offset_y                       = 0u;                                   ///< Panel GRAM row offset
    lhal_if_v2_pixel_format_t native_format = lhal_if_v2_pixel_format_rgb565_be();  ///< Panel native pixel format

    bool bgr_order      = false;  ///< True for BGR subpixel order (MADCTL bit 3)
    bool invert_color   = false;  ///< True to issue INVON (0x21) instead of INVOFF (0x20)
    bool bl_active_high = true;   ///< True if backlight turns on with logic HIGH

    /// Optional custom initialization command table (NULL uses default MIPI DCS
    /// sequence: SWRESET -> SLPOUT -> COLMOD -> MADCTL -> INV -> DISPON).
    /// Format per entry: [param_len, cmd, param0, ..., param_{len-1}]; terminated
    /// by param_len == 0xFF. (param_len bit 7 = 0x80 requests a 120 ms delay after).
    const uint8_t* init_cmds = nullptr;

    /// Allocator for temporary DMA/packing staging (`usage_t::Temp`).
    /// NULL selects the allocator of the resource domain the bus passed to
    /// `begin()` belongs to (none for a remote bus). Staging falls back to a
    /// small stack buffer when an allocation fails or when
    /// `temp_alloc_max_bytes` is 0.
    lhal::v2::memory::Allocator* allocator = nullptr;
    /// Cap for one temporary staging allocation. 0 never allocates (stack staging only).
    size_t temp_alloc_max_bytes = 4096u;

    /// GPIO group that drives RST / BL. NULL selects the GPIO group of the
    /// resource domain the bus passed to `begin()` belongs to, so the panel's
    /// control pins resolve on the same device as its SPI pins (never on the
    /// default Hal's when the bus belongs to another domain). Set it when
    /// RST / BL sit on another group (an I/O expander, for example), and for
    /// a remote bus, which carries no local resources: there `begin()` returns
    /// INVALID_ARGUMENT for RST / BL without a group.
    lhal::v2::gpio::GPIOGroup* gpio = nullptr;

    /// Hint for async-capable backends (e.g. ESP-IDF esp_lcd SPI transaction queue depth).
    uint8_t trans_queue_depth = 10u;
};

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_SPI_PANEL_CONFIG_HPP_
