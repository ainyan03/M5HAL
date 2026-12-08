// SPDX-License-Identifier: MIT
#pragma once

// Fake mirror of ESP-IDF's driver/gpio.h. The espidf slave backend only
// uses this to manually mux SDA/SCL into the I2C peripheral at init() and
// restore the pins at close() -- pure hardware-routing side effects, not
// part of the ISR-driven state machine under test. No-ops throughout.

#include <esp_err.h>

#include <cstdint>

enum gpio_num_t : int {};

enum gpio_mode_t {
    GPIO_MODE_INPUT_OUTPUT_OD,
    GPIO_MODE_INPUT_OUTPUT,
    GPIO_MODE_OUTPUT,
};

enum gpio_pull_mode_t {
    GPIO_PULLUP_ONLY,
};

namespace m5hal_hostharness {
inline int gpioFailLevelPin = -1;
inline int gpioFailLevel = -1;
}
inline esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level)
{
    if (static_cast<int>(pin) == m5hal_hostharness::gpioFailLevelPin &&
        static_cast<int>(level) == m5hal_hostharness::gpioFailLevel) return ESP_ERR_INVALID_ARG;
    return ESP_OK;
}
inline esp_err_t gpio_set_direction(gpio_num_t, gpio_mode_t)
{
    return ESP_OK;
}
inline esp_err_t gpio_set_pull_mode(gpio_num_t, gpio_pull_mode_t)
{
    return ESP_OK;
}
inline esp_err_t gpio_reset_pin(gpio_num_t)
{
    return ESP_OK;
}

#if defined(M5HAL_TEST_ESPIDF_SPI_SLAVE_HOST_HARNESS) || defined(M5HAL_TEST_ESPIDF_SPI_MASTER_HOST_HARNESS)
namespace m5hal_hostharness {
inline int spiCsLevel = 1;
}
inline int gpio_get_level(gpio_num_t)
{
    return m5hal_hostharness::spiCsLevel;
}
#endif

#if defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4) || defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN5)
namespace m5hal_hostharness {
inline int i2cLineLevel = 1;
}
inline int gpio_get_level(gpio_num_t)
{
    return m5hal_hostharness::i2cLineLevel;
}
#endif
