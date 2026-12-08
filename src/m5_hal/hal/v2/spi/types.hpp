// SPDX-License-Identifier: MIT
#ifndef M5_HAL_HAL_V2_SPI_TYPES_HPP_
#define M5_HAL_HAL_V2_SPI_TYPES_HPP_

#include <stdint.h>

namespace m5::hal::v2::spi {

/*! @brief Bit transmission order. The values also identify the wire encoding. */
enum class BitOrder : uint8_t { MsbFirst = 0, LsbFirst = 1 };

/*! @brief Clock polarity and phase, with the standard SPI mode numbering. */
enum class Mode : uint8_t { Mode0 = 0, Mode1 = 1, Mode2 = 2, Mode3 = 3 };

namespace detail {

constexpr bool validModeAndBitOrder(Mode mode, BitOrder bit_order)
{
    return mode <= Mode::Mode3 && bit_order <= BitOrder::LsbFirst;
}

}  // namespace detail

}  // namespace m5::hal::v2::spi

#endif
