// SPDX-License-Identifier: MIT
#pragma once
#include <hal/i2c_types.h>
#include <driver/gpio.h>
#include <i2c_master_trace.hpp>
#include <cstddef>

struct i2c_master_bus_t {};
struct i2c_master_dev_t {};
using i2c_master_bus_handle_t = i2c_master_bus_t*;
using i2c_master_dev_handle_t = i2c_master_dev_t*;
struct i2c_master_bus_config_t {
    int i2c_port;
    gpio_num_t sda_io_num;
    gpio_num_t scl_io_num;
    i2c_clock_source_t clk_source;
    uint8_t glitch_ignore_cnt;
    size_t trans_queue_depth;
    struct {
        unsigned enable_internal_pullup : 1;
    } flags;
};
struct i2c_device_config_t {
    i2c_addr_bit_len_t dev_addr_length;
    uint16_t device_address;
    uint32_t scl_speed_hz;
    uint32_t scl_wait_us;
};
struct i2c_master_transmit_multi_buffer_info_t {
    uint8_t* write_buffer;
    size_t buffer_size;
};
inline esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t*, i2c_master_bus_handle_t* out)
{
    if (m5hal_hostharness::i2cMaster.new_bus_error != ESP_OK) return m5hal_hostharness::i2cMaster.new_bus_error;
    static i2c_master_bus_t bus;
    *out = &bus;
    return ESP_OK;
}
inline esp_err_t i2c_del_master_bus(i2c_master_bus_handle_t)
{
    return ESP_OK;
}
inline esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t, const i2c_device_config_t* cfg,
                                           i2c_master_dev_handle_t* out)
{
    m5hal_hostharness::i2cMaster.stall_settings.push_back(cfg->scl_wait_us);
    static i2c_master_dev_t dev;
    *out = &dev;
    return ESP_OK;
}
inline esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t)
{
    return ESP_OK;
}
inline esp_err_t i2c_master_bus_reset(i2c_master_bus_handle_t)
{
    m5hal_hostharness::i2cMaster.calls.emplace_back("reset");
    return m5hal_hostharness::i2cMaster.reset_error;
}
inline esp_err_t i2c_master_probe(i2c_master_bus_handle_t, uint16_t, int ms)
{
    return m5hal_hostharness::completeI2c("probe", ms);
}
inline esp_err_t i2c_master_transmit(i2c_master_dev_handle_t, const uint8_t*, size_t, int ms)
{
    return m5hal_hostharness::completeI2c("write", ms);
}
inline esp_err_t i2c_master_receive(i2c_master_dev_handle_t, uint8_t*, size_t, int ms)
{
    return m5hal_hostharness::completeI2c("read", ms);
}
inline esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t, const uint8_t*, size_t, uint8_t*, size_t, int ms)
{
    return m5hal_hostharness::completeI2c("restart", ms);
}
inline esp_err_t i2c_master_multi_buffer_transmit(i2c_master_dev_handle_t, i2c_master_transmit_multi_buffer_info_t*,
                                                  size_t, int ms)
{
    return m5hal_hostharness::completeI2c("write", ms);
}
