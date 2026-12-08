// SPDX-License-Identifier: MIT
#ifndef M5_HAL_REMOTE_SERVER_BUS_POOL_INL_
#define M5_HAL_REMOTE_SERVER_BUS_POOL_INL_

#include "server_bus_pool.hpp"

#include "../diag.hpp"

#include <cstring>
#include <new>

#if defined(M5HAL_FRAMEWORK_HAS_ARDUINO) && M5HAL_FRAMEWORK_HAS_ARDUINO
#if __has_include(<Arduino.h>)
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#endif
#if __has_include(<soc/soc_caps.h>)
#include <soc/soc_caps.h>
#endif
#endif

// Arduino only counts as an active bus provider when it is
// arduino-esp32: this remote server implementation assumes ESP-IDF-family
// SPI/Wire/task APIs underneath the Arduino surface (SPIClass layout,
// pdMS_TO_TICKS/vTaskDelay/esp_restart). Other Arduino cores (RP2040 /
// SAMD51, see _checker.hpp's variant allowlist) fall through to the
// "!HAS_ACTIVE_PROVIDER_" paths below instead.
#if ((defined(M5HAL_FRAMEWORK_HAS_ARDUINO) && M5HAL_FRAMEWORK_HAS_ARDUINO) && defined(ESP_PLATFORM)) || \
    (defined(M5HAL_FRAMEWORK_HAS_ESPIDF) && M5HAL_FRAMEWORK_HAS_ESPIDF) ||                              \
    (defined(M5HAL_FRAMEWORK_HAS_POSIX) && M5HAL_FRAMEWORK_HAS_POSIX)
#define M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ACTIVE_PROVIDER_ 1
#else
#define M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ACTIVE_PROVIDER_ 0
#endif

#if defined(M5HAL_FRAMEWORK_HAS_ARDUINO) && M5HAL_FRAMEWORK_HAS_ARDUINO && defined(ESP_PLATFORM)
#define M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_ 1
#else
#define M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_ 0
#endif

#if defined(M5HAL_FRAMEWORK_HAS_ESPIDF) && M5HAL_FRAMEWORK_HAS_ESPIDF
#define M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_ 1
#else
#define M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_ 0
#endif

namespace m5::hal::v2::remote {

namespace detail {

template <class Config, class... WireFields>
result_t<void> decodePinConfig(data::ConstDataSpan pin_config, Config& cfg, WireFields... fields)
{
    if (pin_config.size > kServerPinConfigMax) {
        return m5::stl::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    return bus::WireCodec<Config>::decode(pin_config, cfg, fields...);
}

template <typename Slot>
Slot* findFreeBinding(Slot* slots)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (!slots[i].used) {
            return &slots[i];
        }
    }
    return nullptr;
}

bool sameConfigBytes(const uint8_t* cfg, uint8_t cfg_len, data::ConstDataSpan pin_config)
{
    if (cfg_len != pin_config.size) {
        return false;
    }
    if (cfg_len == 0) {
        return true;
    }
    return ::memcmp(cfg, pin_config.data, cfg_len) == 0;
}

template <typename PhysSlot>
void storeConfig(PhysSlot& slot, data::ConstDataSpan pin_config)
{
    if (pin_config.size > 0) {
        ::memcpy(slot.cfg, pin_config.data, pin_config.size);
    }
    slot.cfg_len = static_cast<uint8_t>(pin_config.size);
}

void appendClaimedPin(types::gpio_number_t* pins, size_t& count, types::gpio_number_t pin)
{
    if (pin < 0) {
        return;
    }
    pins[count++] = pin;
}

void notifyPinsClaimed(pins_claimed_fn_t fn, void* ctx, const types::gpio_number_t* pins, size_t count)
{
    if (fn != nullptr && count != 0) {
        fn(ctx, pins, count);
    }
}

bool sameI2CPins(data::ConstDataSpan cfg, types::gpio_number_t scl, types::gpio_number_t sda)
{
    i2c::IBusConfig decoded;
    return bus::WireCodec<i2c::IBusConfig>::decode(cfg, decoded).has_value() && decoded.pin_scl == scl &&
           decoded.pin_sda == sda;
}

bool sameSPIPins(data::ConstDataSpan cfg, types::gpio_number_t clk, types::gpio_number_t mosi,
                 types::gpio_number_t miso)
{
    spi::IBusConfig decoded;
    return bus::WireCodec<spi::IBusConfig>::decode(cfg, decoded).has_value() && decoded.pin_clk == clk &&
           decoded.pin_mosi == mosi && decoded.pin_miso == miso;
}

bool sameUARTPins(data::ConstDataSpan cfg, types::gpio_number_t tx, types::gpio_number_t rx)
{
    uart::IBusConfig decoded;
    return bus::WireCodec<uart::IBusConfig>::decode(cfg, decoded).has_value() && decoded.pin_tx == tx &&
           decoded.pin_rx == rx;
}

bool sameI2SPins(data::ConstDataSpan cfg, types::gpio_number_t bclk, types::gpio_number_t ws, types::gpio_number_t dout,
                 types::gpio_number_t din)
{
    i2s::IBusConfig decoded;
    return bus::WireCodec<i2s::IBusConfig>::decode(cfg, decoded).has_value() && decoded.pin_bclk == bclk &&
           decoded.pin_ws == ws && decoded.pin_dout == dout && decoded.pin_din == din;
}

bool samePDMPins(data::ConstDataSpan cfg, types::gpio_number_t clk, types::gpio_number_t din)
{
    pdm::IBusConfig decoded;
    return bus::WireCodec<pdm::IBusConfig>::decode(cfg, decoded).has_value() && decoded.pin_clk == clk &&
           decoded.pin_din == din;
}

#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
#if !defined(NO_GLOBAL_INSTANCES) && !defined(NO_GLOBAL_WIRE)
bool isArduinoWireInUse(const ServerPhysicalBusPool& phys, ::TwoWire* wire)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (phys.i2c[i].used && phys.i2c[i].arduino_wire == wire) {
            return true;
        }
    }
    return false;
}

#endif

bool isArduinoSPIInUse(const ServerPhysicalBusPool& phys, ::SPIClass* spi)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (phys.spi[i].used && phys.spi[i].arduino_spi == spi) {
            return true;
        }
    }
    return false;
}

::TwoWire* acquireArduinoWireProvider(const ServerPhysicalBusPool& phys)
{
#if !defined(NO_GLOBAL_INSTANCES) && !defined(NO_GLOBAL_WIRE)
    if (!isArduinoWireInUse(phys, &Wire)) {
        return &Wire;
    }
#if defined(SOC_I2C_NUM) && SOC_I2C_NUM > 1
    if (!isArduinoWireInUse(phys, &Wire1)) {
        return &Wire1;
    }
#endif
#else
    (void)phys;
#endif
    return nullptr;
}

::SPIClass* secondaryArduinoSPIProvider()
{
#if defined(SOC_SPI_PERIPH_NUM) && SOC_SPI_PERIPH_NUM > 2 && defined(HSPI)
    alignas(::SPIClass) static uint8_t storage[sizeof(::SPIClass)];
    static ::SPIClass* spi = nullptr;
    if (spi == nullptr) {
        spi = new (storage)::SPIClass(HSPI);
    }
    return spi;
#else
    return nullptr;
#endif
}

::SPIClass* acquireArduinoSPIProvider(const ServerPhysicalBusPool& phys)
{
#if !defined(NO_GLOBAL_INSTANCES) && !defined(NO_GLOBAL_SPI)
    if (!isArduinoSPIInUse(phys, &SPI)) {
        return &SPI;
    }
#endif
    auto* secondary = secondaryArduinoSPIProvider();
    if (secondary != nullptr && !isArduinoSPIInUse(phys, secondary)) {
        return secondary;
    }
    return nullptr;
}
#endif

//! Drop one reference to a physical slot and close it once the last one goes.
//!
//! A failed close is NOT a freed slot. `IBus::close()` reports BUSY without
//! touching the backend when an Access still holds the close barrier, and a
//! backend teardown can fail outright, so in both cases the native resource
//! outlives the release. The slot therefore keeps its identity (pins, config,
//! borrowed native object) and becomes quarantined: the reuse scan refuses it
//! and the free-slot scan skips it because `used` stays set. The error is
//! returned so the peer learns its release did not complete.
result_t<void> releasePhysI2C(ServerPhysicalBusPool& phys, int8_t index)
{
    if (index < 0 || static_cast<size_t>(index) >= kServerBusPoolSlots) {
        return {};
    }
    auto& slot = phys.i2c[static_cast<size_t>(index)];
    if (!slot.used || slot.refcount == 0) {
        return {};
    }
    --slot.refcount;
    M5HAL_DIAG("phys i2c release idx=%d refcount=%u", static_cast<int>(index), static_cast<unsigned>(slot.refcount));
    if (slot.refcount != 0 || slot.adopted) {
        return {};
    }
    auto closed = slot.bus.close();
    if (!closed.has_value()) {
        slot.quarantined = true;
        M5HAL_DIAG("phys i2c quarantine idx=%d", static_cast<int>(index));
        return closed;
    }
    slot.used    = false;
    slot.adopted = false;
    slot.cfg_len = 0;
#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
    slot.arduino_wire = nullptr;
#endif
    return {};
}

result_t<void> releasePhysSPI(ServerPhysicalBusPool& phys, int8_t index)
{
    if (index < 0 || static_cast<size_t>(index) >= kServerBusPoolSlots) {
        return {};
    }
    auto& slot = phys.spi[static_cast<size_t>(index)];
    if (!slot.used || slot.refcount == 0) {
        return {};
    }
    --slot.refcount;
    if (slot.refcount != 0 || slot.adopted) {
        return {};
    }
    auto closed = slot.bus.close();
    if (!closed.has_value()) {
        slot.quarantined = true;
        M5HAL_DIAG("phys spi quarantine idx=%d", static_cast<int>(index));
        return closed;
    }
    slot.used    = false;
    slot.adopted = false;
    slot.cfg_len = 0;
#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
    slot.arduino_spi = nullptr;
#endif
    return {};
}

result_t<void> releasePhysUART(ServerPhysicalBusPool& phys, int8_t index)
{
    if (index < 0 || static_cast<size_t>(index) >= kServerBusPoolSlots) {
        return {};
    }
    auto& slot = phys.uart[static_cast<size_t>(index)];
    if (!slot.used || slot.refcount == 0) {
        return {};
    }
    --slot.refcount;
    if (slot.refcount != 0) {
        return {};
    }
    auto closed = slot.bus.close();
    if (!closed.has_value()) {
        slot.quarantined = true;
        M5HAL_DIAG("phys uart quarantine idx=%d", static_cast<int>(index));
        return closed;
    }
    slot.used    = false;
    slot.cfg_len = 0;
    return {};
}

result_t<void> releasePhysI2S(ServerPhysicalBusPool& phys, int8_t index)
{
    if (index < 0 || static_cast<size_t>(index) >= kServerBusPoolSlots) {
        return {};
    }
    auto& slot = phys.i2s[static_cast<size_t>(index)];
    if (!slot.used || slot.refcount == 0) {
        return {};
    }
    --slot.refcount;
    if (slot.refcount != 0) {
        return {};
    }
    auto closed = slot.bus.close();
    if (!closed.has_value()) {
        slot.quarantined = true;
        M5HAL_DIAG("phys i2s quarantine idx=%d", static_cast<int>(index));
        return closed;
    }
    slot.used    = false;
    slot.cfg_len = 0;
    return {};
}

result_t<void> releasePhysPDM(ServerPhysicalBusPool& phys, int8_t index)
{
    if (index < 0 || static_cast<size_t>(index) >= kServerBusPoolSlots) {
        return {};
    }
    auto& slot = phys.pdm[static_cast<size_t>(index)];
    if (!slot.used || slot.refcount == 0) {
        return {};
    }
    if (--slot.refcount != 0) {
        return {};
    }
    auto closed = slot.bus.close();
    if (!closed.has_value()) {
        slot.quarantined = true;
        M5HAL_DIAG("phys pdm quarantine idx=%d", static_cast<int>(index));
        return closed;
    }
    slot.used    = false;
    slot.cfg_len = 0;
    return {};
}

result_t<int8_t> acquirePhysI2C(ServerPhysicalBusPool& phys, data::ConstDataSpan pin_config, types::gpio_number_t scl,
                                types::gpio_number_t sda)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        auto& slot = phys.i2c[i];
        if (!slot.used || !sameI2CPins({slot.cfg, slot.cfg_len}, scl, sda)) {
            continue;
        }
        // A slot whose close failed still owns its native resource; handing it
        // back out would share a bus nobody can vouch for. Refuse instead.
        if (slot.quarantined) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (!sameConfigBytes(slot.cfg, slot.cfg_len, pin_config)) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (slot.refcount == 0xFFu) {
            return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
        }
        M5HAL_DIAG("phys i2c reuse idx=%d refcount=%u", static_cast<int>(i), static_cast<unsigned>(slot.refcount + 1));
        ++slot.refcount;
        return static_cast<int8_t>(i);
    }

    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        auto& slot = phys.i2c[i];
        if (slot.used) {
            continue;
        }
        const auto cfg = i2c::BusConfig{}.setPinScl(scl).setPinSda(sda);
#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
        auto* wire = acquireArduinoWireProvider(phys);
        if (wire == nullptr) {
            return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
        }
        std::unique_ptr<i2c::IBus> backend{new (std::nothrow) i2c::Bus_arduino()};
        if (!backend) {
            return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
        }
        auto r = static_cast<i2c::Bus_arduino*>(backend.get())->init(cfg, native::borrowed(*wire));
        if (r.has_value()) {
            r = slot.bus.adoptPortableBackend(std::move(backend), cfg);
        }
#else
        auto r = slot.bus.init(cfg);
#endif
        if (!r.has_value()) {
            return m5::stl::make_unexpected(r.error());
        }
        storeConfig(slot, pin_config);
        slot.adopted  = false;
        slot.refcount = 1;
        slot.used     = true;
#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
        slot.arduino_wire = wire;
#endif
        M5HAL_DIAG("phys i2c create idx=%d scl=%d sda=%d", static_cast<int>(i), static_cast<int>(scl),
                   static_cast<int>(sda));
        return static_cast<int8_t>(i);
    }
    return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
}

result_t<int8_t> acquirePhysSPI(ServerPhysicalBusPool& phys, data::ConstDataSpan pin_config, types::gpio_number_t clk,
                                types::gpio_number_t mosi, types::gpio_number_t miso)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        auto& slot = phys.spi[i];
        if (!slot.used || !sameSPIPins({slot.cfg, slot.cfg_len}, clk, mosi, miso)) {
            continue;
        }
        // A slot whose close failed still owns its native resource; handing it
        // back out would share a bus nobody can vouch for. Refuse instead.
        if (slot.quarantined) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (!sameConfigBytes(slot.cfg, slot.cfg_len, pin_config)) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (slot.refcount == 0xFFu) {
            return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
        }
        ++slot.refcount;
        return static_cast<int8_t>(i);
    }

    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        auto& slot = phys.spi[i];
        if (slot.used) {
            continue;
        }
        const auto cfg = spi::BusConfig{}.setPinClk(clk).setPinMosi(mosi).setPinMiso(miso);
#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
        auto* spi = acquireArduinoSPIProvider(phys);
        if (spi == nullptr) {
            return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
        }
        std::unique_ptr<spi::IBus> backend{new (std::nothrow) spi::Bus_arduino()};
        if (!backend) {
            return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
        }
        auto r = static_cast<spi::Bus_arduino*>(backend.get())->init(cfg, native::borrowed(*spi));
        if (r.has_value()) {
            r = slot.bus.adoptPortableBackend(std::move(backend), cfg);
        }
#else
        auto r = slot.bus.init(cfg);
#endif
        if (!r.has_value()) {
            return m5::stl::make_unexpected(r.error());
        }
        storeConfig(slot, pin_config);
        slot.adopted  = false;
        slot.refcount = 1;
        slot.used     = true;
#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
        slot.arduino_spi = spi;
#endif
        return static_cast<int8_t>(i);
    }
    return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
}

#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_
result_t<int8_t> acquirePhysUART(ServerPhysicalBusPool& phys, data::ConstDataSpan pin_config, types::gpio_number_t tx,
                                 types::gpio_number_t rx, uint8_t port, size_t rxsz, size_t txsz)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        auto& slot = phys.uart[i];
        if (!slot.used || !sameUARTPins({slot.cfg, slot.cfg_len}, tx, rx)) {
            continue;
        }
        // A slot whose close failed still owns its native resource; handing it
        // back out would share a bus nobody can vouch for. Refuse instead.
        if (slot.quarantined) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (!sameConfigBytes(slot.cfg, slot.cfg_len, pin_config)) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (slot.refcount == 0xFFu) {
            return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
        }
        ++slot.refcount;
        return static_cast<int8_t>(i);
    }

    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        auto& slot = phys.uart[i];
        if (slot.used) {
            continue;
        }
        uart::BusConfig cfg = uart::BusConfig{}.setPinTx(tx).setPinRx(rx);
        cfg.rx_buffer_size  = rxsz > 0 ? rxsz : 2048;
        cfg.tx_buffer_size  = txsz > 0 ? txsz : 512;
        // The wire cannot express "any port" explicitly; hosts always send 0.
        // Port 0 usually carries the device console, so treat 0 as auto and
        // probe the spare controllers first. An explicit nonzero port is
        // honored as-is.
        const uint8_t candidates_auto[]  = {1, 2, 0};
        const uint8_t candidates_fixed[] = {port};
        const uint8_t* candidates        = (port == 0) ? candidates_auto : candidates_fixed;
        const size_t candidate_count     = (port == 0) ? sizeof(candidates_auto) : sizeof(candidates_fixed);
        result_t<void> r                 = m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
        for (size_t c = 0; c < candidate_count; ++c) {
            std::unique_ptr<uart::IBus> backend{new (std::nothrow) uart::Bus_espidf()};
            if (!backend) {
                return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
            }
            r = static_cast<uart::Bus_espidf*>(backend.get())
                    ->init(cfg, native::managed(uart::NativePort{static_cast<::uart_port_t>(candidates[c])}));
            if (r.has_value()) {
                r = slot.bus.adoptPortableBackend(std::move(backend), cfg);
            }
            if (r.has_value()) {
                break;
            }
        }
        if (!r.has_value()) {
            return m5::stl::make_unexpected(r.error());
        }
        storeConfig(slot, pin_config);
        slot.refcount = 1;
        slot.used     = true;
        return static_cast<int8_t>(i);
    }
    return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
}
#endif

// Needs the std I2S driver (IDF5) — mirror createI2S's guard, not just the
// espidf one, or arduino-core-2.x builds hit ESP-IDF provider unavailable.
#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_ && defined(M5HAL_ESPIDF_I2S_HAS_STD) && M5HAL_ESPIDF_I2S_HAS_STD
result_t<int8_t> acquirePhysI2S(ServerPhysicalBusPool& phys, data::ConstDataSpan pin_config,
                                const i2s::IBusConfig& decoded)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        auto& slot = phys.i2s[i];
        if (!slot.used || !sameI2SPins({slot.cfg, slot.cfg_len}, decoded.pin_bclk, decoded.pin_ws, decoded.pin_dout,
                                       decoded.pin_din)) {
            continue;
        }
        // A slot whose close failed still owns its native resource; handing it
        // back out would share a bus nobody can vouch for. Refuse instead.
        if (slot.quarantined) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (!sameConfigBytes(slot.cfg, slot.cfg_len, pin_config)) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (slot.refcount == 0xFFu) {
            return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
        }
        ++slot.refcount;
        return static_cast<int8_t>(i);
    }

    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        auto& slot = phys.i2s[i];
        if (slot.used) {
            continue;
        }
        auto cfg = decoded;
        if (cfg.tx_buffer_size == 0) cfg.tx_buffer_size = 8192;
        if (cfg.rx_buffer_size == 0) cfg.rx_buffer_size = 8192;
        auto r = slot.bus.init(cfg);
        if (!r.has_value()) {
            return m5::stl::make_unexpected(r.error());
        }
        storeConfig(slot, pin_config);
        slot.refcount = 1;
        slot.used     = true;
        return static_cast<int8_t>(i);
    }
    return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
}
#endif

#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_ && defined(M5HAL_ESPIDF_PDM_HAS_RX_PCM) && \
    M5HAL_ESPIDF_PDM_HAS_RX_PCM
result_t<int8_t> acquirePhysPDM(ServerPhysicalBusPool& phys, data::ConstDataSpan pin_config,
                                const pdm::IBusConfig& decoded)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        auto& slot = phys.pdm[i];
        if (!slot.used || !samePDMPins({slot.cfg, slot.cfg_len}, decoded.pin_clk, decoded.pin_din)) {
            continue;
        }
        // A slot whose close failed still owns its native resource; handing it
        // back out would share a bus nobody can vouch for. Refuse instead.
        if (slot.quarantined) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (!sameConfigBytes(slot.cfg, slot.cfg_len, pin_config)) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (slot.refcount == 0xFFu) {
            return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
        }
        ++slot.refcount;
        return static_cast<int8_t>(i);
    }
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        auto& slot = phys.pdm[i];
        if (slot.used) {
            continue;
        }
        auto cfg = decoded;
        if (cfg.rx_buffer_size == 0) cfg.rx_buffer_size = 8192;
        auto initialized = slot.bus.init(cfg);
        if (!initialized.has_value()) {
            return m5::stl::make_unexpected(initialized.error());
        }
        storeConfig(slot, pin_config);
        slot.refcount = 1;
        slot.used     = true;
        return static_cast<int8_t>(i);
    }
    return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
}
#endif

}  // namespace detail

#if M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
result_t<void> ServerPhysicalBusPool::adoptI2C(::TwoWire& wire, types::gpio_number_t scl, types::gpio_number_t sda)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (i2c[i].used && detail::sameI2CPins({i2c[i].cfg, i2c[i].cfg_len}, scl, sda)) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (i2c[i].used && i2c[i].arduino_wire == &wire) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
    }
    auto* slot = detail::findFreeBinding(i2c);
    if (slot == nullptr) {
        return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    std::unique_ptr<i2c::IBus> backend{new (std::nothrow) i2c::Bus_arduino()};
    if (!backend) {
        return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    i2c::IBusConfig adopted_config = i2c::IBusConfig{}.setPinScl(scl).setPinSda(sda);
    auto initialized = static_cast<i2c::Bus_arduino*>(backend.get())->init(adopted_config, native::borrowed(wire));
    if (!initialized.has_value()) {
        return m5::stl::make_unexpected(initialized.error());
    }
    auto adopted_backend =
        slot->bus.adoptBackend(std::move(backend), i2c::LogicalBusConfig{}.setPinScl(scl).setPinSda(sda));
    if (!adopted_backend.has_value()) {
        return m5::stl::make_unexpected(adopted_backend.error());
    }

    using Codec = bus::WireCodec<i2c::IBusConfig>;
    uint8_t cfg[Codec::kSize];
    (void)Codec::encode({cfg, sizeof(cfg)}, adopted_config);
    detail::storeConfig(*slot, {cfg, sizeof(cfg)});
    slot->adopted      = true;
    slot->refcount     = 0;
    slot->used         = true;
    slot->arduino_wire = &wire;
    M5HAL_DIAG("adopt i2c scl=%d sda=%d", static_cast<int>(scl), static_cast<int>(sda));
    return {};
}

result_t<void> ServerPhysicalBusPool::adoptSPI(::SPIClass& spi, types::gpio_number_t clk, types::gpio_number_t mosi,
                                               types::gpio_number_t miso)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (this->spi[i].used && detail::sameSPIPins({this->spi[i].cfg, this->spi[i].cfg_len}, clk, mosi, miso)) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
        if (this->spi[i].used && this->spi[i].arduino_spi == &spi) {
            return m5::stl::make_unexpected(error_t::INVALID_STATE);
        }
    }
    auto* slot = detail::findFreeBinding(this->spi);
    if (slot == nullptr) {
        return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    std::unique_ptr<spi::IBus> backend{new (std::nothrow) spi::Bus_arduino()};
    if (!backend) {
        return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    const spi::IBusConfig adopted_config = spi::IBusConfig{}.setPinClk(clk).setPinMosi(mosi).setPinMiso(miso);
    auto initialized = static_cast<spi::Bus_arduino*>(backend.get())->init(adopted_config, native::borrowed(spi));
    if (!initialized.has_value()) {
        return m5::stl::make_unexpected(initialized.error());
    }
    auto adopted_backend = slot->bus.adoptBackend(
        std::move(backend), spi::LogicalBusConfig{}.setPinClk(clk).setPinMosi(mosi).setPinMiso(miso));
    if (!adopted_backend.has_value()) {
        return m5::stl::make_unexpected(adopted_backend.error());
    }

    using Codec = bus::WireCodec<spi::IBusConfig>;
    uint8_t cfg[Codec::kSize];
    (void)Codec::encode({cfg, sizeof(cfg)}, adopted_config);
    detail::storeConfig(*slot, {cfg, sizeof(cfg)});
    slot->adopted     = true;
    slot->refcount    = 0;
    slot->used        = true;
    slot->arduino_spi = &spi;
    return {};
}
#endif

result_t<void> createI2C(I2CSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx)
{
#if !M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ACTIVE_PROVIDER_
    (void)slots;
    (void)phys;
    (void)bus_id;
    (void)pin_config;
    (void)server;
    (void)pins_claimed_fn;
    (void)pins_claimed_ctx;
    return m5::stl::make_unexpected(error_t::UNSUPPORTED);
#else
    i2c::IBusConfig cfg;
    auto valid = detail::decodePinConfig(pin_config, cfg);
    if (!valid.has_value()) {
        return valid;
    }
    if (cfg.pin_scl < 0 || cfg.pin_sda < 0) {
        return m5::stl::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    I2CSlot* slot = detail::findFreeBinding(slots);
    if (slot == nullptr) {
        return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
    }

    const auto scl = cfg.pin_scl;
    const auto sda = cfg.pin_sda;

    auto phys_index = detail::acquirePhysI2C(phys, pin_config, scl, sda);
    if (!phys_index.has_value()) {
        return m5::stl::make_unexpected(phys_index.error());
    }

    slot->acc_cfg = i2c::MasterAccessConfig{};
    slot->acc =
        new (slot->acc_buf) i2c::MasterAccessor{phys.i2c[static_cast<size_t>(phys_index.value())].bus, slot->acc_cfg};
    slot->bus_id = bus_id;
    slot->phys   = phys_index.value();
    slot->used   = true;

    auto reg = server.registerI2C(bus_id, *slot->acc);
    if (!reg.has_value()) {
        slot->acc->~MasterAccessor();
        slot->acc  = nullptr;
        slot->used = false;
        slot->phys = -1;
        (void)detail::releasePhysI2C(phys, phys_index.value());
        return reg;
    }
    types::gpio_number_t claimed[2];
    size_t claimed_count = 0;
    detail::appendClaimedPin(claimed, claimed_count, scl);
    detail::appendClaimedPin(claimed, claimed_count, sda);
    detail::notifyPinsClaimed(pins_claimed_fn, pins_claimed_ctx, claimed, claimed_count);
    return {};
#endif
}

//! Tear the logical binding down and report what the physical release did.
//!
//! The binding-local teardown (runner unregister, accessor destruction) always
//! completes: those are this pool's own objects and leaking them helps nobody.
//! Only the physical release can fail, and its error is returned so the peer is
//! not told a bus went away while its native resource is still held. Releasing
//! a bus_id that is not bound stays a success -- release is idempotent on the
//! wire.
result_t<void> releaseI2C(I2CSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, bytecode::BytecodeRunner& runner)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (slots[i].used && slots[i].bus_id == bus_id) {
            const int8_t phys_index = slots[i].phys;
            runner.unregisterI2C(bus_id);
            if (slots[i].acc != nullptr) {
                slots[i].acc->~MasterAccessor();
                slots[i].acc = nullptr;
            }
            slots[i].phys = -1;
            slots[i].used = false;
            return detail::releasePhysI2C(phys, phys_index);
        }
    }
    return {};
}

// ---- SPI pool ---------------------------------------------------------------

result_t<void> createSPI(SPISlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx)
{
#if !M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ACTIVE_PROVIDER_
    (void)slots;
    (void)phys;
    (void)bus_id;
    (void)pin_config;
    (void)server;
    (void)pins_claimed_fn;
    (void)pins_claimed_ctx;
    return m5::stl::make_unexpected(error_t::UNSUPPORTED);
#else
    spi::IBusConfig cfg;
    auto valid = detail::decodePinConfig(pin_config, cfg);
    if (!valid.has_value()) {
        return valid;
    }
    if (cfg.pin_clk < 0) {
        return m5::stl::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    SPISlot* slot = detail::findFreeBinding(slots);
    if (slot == nullptr) {
        return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
    }

    const auto clk  = cfg.pin_clk;
    const auto mosi = cfg.pin_mosi;
    const auto miso = cfg.pin_miso;

    auto phys_index = detail::acquirePhysSPI(phys, pin_config, clk, mosi, miso);
    if (!phys_index.has_value()) {
        return m5::stl::make_unexpected(phys_index.error());
    }

    // The legacy wire configuration has no access budget. The server operator
    // supplies it explicitly until the protocol carries an interval budget.
    slot->acc_cfg        = spi::MasterAccessConfig{};
    slot->acc_cfg.pin_cs = -1;
    slot->acc_cfg.freq   = 1000000;
    slot->acc =
        new (slot->acc_buf) spi::MasterAccessor{phys.spi[static_cast<size_t>(phys_index.value())].bus, slot->acc_cfg};
    slot->bus_id = bus_id;
    slot->phys   = phys_index.value();
    slot->used   = true;

    auto reg = server.registerSPI(bus_id, *slot->acc);
    if (!reg.has_value()) {
        slot->acc->~MasterAccessor();
        slot->acc  = nullptr;
        slot->used = false;
        slot->phys = -1;
        (void)detail::releasePhysSPI(phys, phys_index.value());
        return reg;
    }
    types::gpio_number_t claimed[3];
    size_t claimed_count = 0;
    detail::appendClaimedPin(claimed, claimed_count, clk);
    detail::appendClaimedPin(claimed, claimed_count, mosi);
    detail::appendClaimedPin(claimed, claimed_count, miso);
    detail::notifyPinsClaimed(pins_claimed_fn, pins_claimed_ctx, claimed, claimed_count);
    return {};
#endif
}

//! Tear the logical binding down and report what the physical release did.
//!
//! The binding-local teardown (runner unregister, accessor destruction) always
//! completes: those are this pool's own objects and leaking them helps nobody.
//! Only the physical release can fail, and its error is returned so the peer is
//! not told a bus went away while its native resource is still held. Releasing
//! a bus_id that is not bound stays a success -- release is idempotent on the
//! wire.
result_t<void> releaseSPI(SPISlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, bytecode::BytecodeRunner& runner)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (slots[i].used && slots[i].bus_id == bus_id) {
            const int8_t phys_index = slots[i].phys;
            runner.unregisterSPI(bus_id);
            if (slots[i].acc != nullptr) {
                slots[i].acc->~MasterAccessor();
                slots[i].acc = nullptr;
            }
            slots[i].phys = -1;
            slots[i].used = false;
            return detail::releasePhysSPI(phys, phys_index);
        }
    }
    return {};
}

// ---- UART pool --------------------------------------------------------------

result_t<void> createUART(UARTSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                          Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx)
{
#if !M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_
    (void)slots;
    (void)phys;
    (void)bus_id;
    (void)pin_config;
    (void)server;
    (void)pins_claimed_fn;
    (void)pins_claimed_ctx;
    return m5::stl::make_unexpected(error_t::UNSUPPORTED);
#else
    uart::IBusConfig cfg;
    uint8_t port = 0;
    auto valid   = detail::decodePinConfig(pin_config, cfg, &port);
    if (!valid.has_value()) {
        return valid;
    }
    UARTSlot* slot = detail::findFreeBinding(slots);
    if (slot == nullptr) {
        return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    const auto tx = cfg.pin_tx;
    const auto rx = cfg.pin_rx;

    auto phys_index = detail::acquirePhysUART(phys, pin_config, tx, rx, port, cfg.rx_buffer_size, cfg.tx_buffer_size);
    if (!phys_index.has_value()) {
        return m5::stl::make_unexpected(phys_index.error());
    }

    // The legacy wire configuration has no access budget. The server operator
    // supplies it explicitly until the protocol carries an interval budget.
    slot->acc_cfg                    = uart::AccessConfig{};
    slot->acc_cfg.baud_rate          = 115200;
    slot->acc_cfg.first_byte_timeout = m5::hal::v2::bus::WaitFor::ms(100);
    slot->acc_cfg.inter_byte_timeout = m5::hal::v2::bus::WaitFor::ms(5);
    slot->acc_cfg.write_timeout      = m5::hal::v2::bus::WaitFor::ms(200);
    slot->acc =
        new (slot->acc_buf) uart::Accessor{phys.uart[static_cast<size_t>(phys_index.value())].bus, slot->acc_cfg};
    slot->bus_id = bus_id;
    slot->phys   = phys_index.value();
    slot->used   = true;

    auto reg = server.registerUART(bus_id, *slot->acc);
    if (!reg.has_value()) {
        slot->acc->~Accessor();
        slot->acc  = nullptr;
        slot->used = false;
        slot->phys = -1;
        (void)detail::releasePhysUART(phys, phys_index.value());
        return reg;
    }
    types::gpio_number_t claimed[2];
    size_t claimed_count = 0;
    detail::appendClaimedPin(claimed, claimed_count, tx);
    detail::appendClaimedPin(claimed, claimed_count, rx);
    detail::notifyPinsClaimed(pins_claimed_fn, pins_claimed_ctx, claimed, claimed_count);
    return {};
#endif
}

//! Tear the logical binding down and report what the physical release did.
//!
//! The binding-local teardown (runner unregister, accessor destruction) always
//! completes: those are this pool's own objects and leaking them helps nobody.
//! Only the physical release can fail, and its error is returned so the peer is
//! not told a bus went away while its native resource is still held. Releasing
//! a bus_id that is not bound stays a success -- release is idempotent on the
//! wire.
result_t<void> releaseUART(UARTSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id,
                           bytecode::BytecodeRunner& runner)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (slots[i].used && slots[i].bus_id == bus_id) {
            const int8_t phys_index = slots[i].phys;
            runner.unregisterUART(bus_id);
            if (slots[i].acc != nullptr) {
                slots[i].acc->~Accessor();
                slots[i].acc = nullptr;
            }
            slots[i].phys = -1;
            slots[i].used = false;
            return detail::releasePhysUART(phys, phys_index);
        }
    }
    return {};
}

// ---- I2S pool ---------------------------------------------------------------

result_t<void> createI2S(I2SSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx)
{
    i2s::IBusConfig cfg;
    auto valid = detail::decodePinConfig(pin_config, cfg);
    if (!valid.has_value()) {
        return valid;
    }
    const auto bclk = cfg.pin_bclk;
    const auto ws   = cfg.pin_ws;
    const auto dout = cfg.pin_dout;
    const auto din  = cfg.pin_din;
    if (bclk < 0 || ws < 0 || (dout < 0 && din < 0)) {
        return m5::stl::make_unexpected(error_t::INVALID_ARGUMENT);
    }

#if !M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_ || !defined(M5HAL_ESPIDF_I2S_HAS_STD) || \
    !M5HAL_ESPIDF_I2S_HAS_STD
    (void)slots;
    (void)phys;
    (void)bus_id;
    (void)server;
    (void)pins_claimed_fn;
    (void)pins_claimed_ctx;
    return m5::stl::make_unexpected(error_t::UNSUPPORTED);
#else
    I2SSlot* slot = detail::findFreeBinding(slots);
    if (slot == nullptr) {
        return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
    }

    auto phys_index = detail::acquirePhysI2S(phys, pin_config, cfg);
    if (!phys_index.has_value()) {
        return m5::stl::make_unexpected(phys_index.error());
    }

    // Fallback stream parameters. The remote I2S proxy sends BusConfigure in the
    // same script immediately before each BusStreamTransfer, so caller
    // AccessConfig values override these defaults for real transfers.
    // The legacy wire configuration has no access budget. The server operator
    // supplies it explicitly until the protocol carries an interval budget.
    slot->acc_cfg                 = i2s::AccessConfig{};
    slot->acc_cfg.sample_rate_hz  = 16000;
    slot->acc_cfg.bits_per_sample = 16;
    slot->acc_cfg.channels        = 2;
    slot->acc_cfg.write_timeout   = m5::hal::v2::bus::WaitFor::ms(200);
    slot->acc_cfg.read_timeout    = m5::hal::v2::bus::WaitFor::ms(200);

    auto& bus = phys.i2s[static_cast<size_t>(phys_index.value())].bus;
    if (dout >= 0 && din >= 0) {
        slot->acc = new (slot->acc_buf) i2s::Accessor{bus, slot->acc_cfg};
        auto reg  = server.registerI2S(bus_id, *slot->acc);
        if (!reg.has_value()) {
            slot->acc->~Accessor();
            slot->acc = nullptr;
            (void)detail::releasePhysI2S(phys, phys_index.value());
            return reg;
        }
    } else if (dout >= 0) {
        slot->tx = new (slot->tx_buf) i2s::TxAccessor{bus, slot->acc_cfg};
        auto reg = server.registerI2S(bus_id, *slot->tx);
        if (!reg.has_value()) {
            slot->tx->~TxAccessor();
            slot->tx = nullptr;
            (void)detail::releasePhysI2S(phys, phys_index.value());
            return reg;
        }
    } else if (din >= 0) {
        slot->rx = new (slot->rx_buf) i2s::RxAccessor{bus, slot->acc_cfg};
        auto reg = server.registerI2S(bus_id, *slot->rx);
        if (!reg.has_value()) {
            slot->rx->~RxAccessor();
            slot->rx = nullptr;
            (void)detail::releasePhysI2S(phys, phys_index.value());
            return reg;
        }
    }

    slot->bus_id = bus_id;
    slot->phys   = phys_index.value();
    slot->used   = true;
    types::gpio_number_t claimed[4];
    size_t claimed_count = 0;
    detail::appendClaimedPin(claimed, claimed_count, bclk);
    detail::appendClaimedPin(claimed, claimed_count, ws);
    detail::appendClaimedPin(claimed, claimed_count, dout);
    detail::appendClaimedPin(claimed, claimed_count, din);
    detail::notifyPinsClaimed(pins_claimed_fn, pins_claimed_ctx, claimed, claimed_count);
    return {};
#endif
}

//! Tear the logical binding down and report what the physical release did.
//!
//! The binding-local teardown (runner unregister, accessor destruction) always
//! completes: those are this pool's own objects and leaking them helps nobody.
//! Only the physical release can fail, and its error is returned so the peer is
//! not told a bus went away while its native resource is still held. Releasing
//! a bus_id that is not bound stays a success -- release is idempotent on the
//! wire.
result_t<void> releaseI2S(I2SSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, bytecode::BytecodeRunner& runner)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (slots[i].used && slots[i].bus_id == bus_id) {
            const int8_t phys_index = slots[i].phys;
            runner.unregisterI2S(bus_id);
            if (slots[i].acc) {
                slots[i].acc->~Accessor();
                slots[i].acc = nullptr;
            } else if (slots[i].tx) {
                slots[i].tx->~TxAccessor();
                slots[i].tx = nullptr;
            }
            if (slots[i].rx) {
                slots[i].rx->~RxAccessor();
                slots[i].rx = nullptr;
            }
            slots[i].phys = -1;
            slots[i].used = false;
            return detail::releasePhysI2S(phys, phys_index);
        }
    }
    return {};
}

result_t<void> createPDM(PDMSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx)
{
    pdm::IBusConfig cfg;
    auto valid = detail::decodePinConfig(pin_config, cfg);
    if (!valid.has_value()) {
        return valid;
    }
    const auto clk = cfg.pin_clk;
    const auto din = cfg.pin_din;
    if (clk < 0 || din < 0) {
        return m5::stl::make_unexpected(error_t::INVALID_ARGUMENT);
    }
#if !M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_ || !defined(M5HAL_ESPIDF_PDM_HAS_RX_PCM) || \
    !M5HAL_ESPIDF_PDM_HAS_RX_PCM
    (void)slots;
    (void)phys;
    (void)bus_id;
    (void)server;
    (void)pins_claimed_fn;
    (void)pins_claimed_ctx;
    return m5::stl::make_unexpected(error_t::UNSUPPORTED);
#else
    PDMSlot* slot = detail::findFreeBinding(slots);
    if (slot == nullptr) {
        return m5::stl::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    auto phys_index = detail::acquirePhysPDM(phys, pin_config, cfg);
    if (!phys_index.has_value()) {
        return m5::stl::make_unexpected(phys_index.error());
    }
    // The legacy wire configuration has no access budget. The server operator
    // supplies it explicitly until the protocol carries an interval budget.
    slot->acc_cfg                 = pdm::AccessConfig{};
    slot->acc_cfg.sample_rate_hz  = 16000;
    slot->acc_cfg.bits_per_sample = 16;
    slot->acc_cfg.channels        = 1;
    slot->acc_cfg.read_timeout    = m5::hal::v2::bus::WaitFor::ms(200);
    auto& bus                     = phys.pdm[static_cast<size_t>(phys_index.value())].bus;
    slot->rx                      = new (slot->rx_buf) pdm::RxAccessor{bus, slot->acc_cfg};
    auto registered               = server.registerPDM(bus_id, *slot->rx);
    if (!registered.has_value()) {
        slot->rx->~RxAccessor();
        slot->rx = nullptr;
        (void)detail::releasePhysPDM(phys, phys_index.value());
        return registered;
    }
    slot->bus_id                         = bus_id;
    slot->phys                           = phys_index.value();
    slot->used                           = true;
    const types::gpio_number_t claimed[] = {clk, din};
    detail::notifyPinsClaimed(pins_claimed_fn, pins_claimed_ctx, claimed, 2);
    return {};
#endif
}

//! Tear the logical binding down and report what the physical release did.
//!
//! The binding-local teardown (runner unregister, accessor destruction) always
//! completes: those are this pool's own objects and leaking them helps nobody.
//! Only the physical release can fail, and its error is returned so the peer is
//! not told a bus went away while its native resource is still held. Releasing
//! a bus_id that is not bound stays a success -- release is idempotent on the
//! wire.
result_t<void> releasePDM(PDMSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, bytecode::BytecodeRunner& runner)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (slots[i].used && slots[i].bus_id == bus_id) {
            const int8_t phys_index = slots[i].phys;
            runner.unregisterPDM(bus_id);
            slots[i].rx->~RxAccessor();
            slots[i].rx   = nullptr;
            slots[i].phys = -1;
            slots[i].used = false;
            return detail::releasePhysPDM(phys, phys_index);
        }
    }
    return {};
}

//! Release every binding this pool holds, then report the first failure.
//!
//! Disconnect teardown must visit all of them, so a failing release never
//! short-circuits the sweep; the diagnosis is carried out instead of dropped.
//! Physical slots whose close failed stay quarantined in the (connection-
//! independent) physical pool, so a reconnect cannot re-acquire them.
result_t<void> ServerBusPool::releaseAll()
{
    if (server == nullptr || phys == nullptr) {
        return {};
    }
    auto& runner         = server->runner();
    result_t<void> first = {};
    auto keepFirst       = [&first](const result_t<void>& r) {
        if (!r.has_value() && first.has_value()) {
            first = m5::stl::make_unexpected(r.error());
        }
    };
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (i2c[i].used) {
            keepFirst(releaseI2C(i2c, *phys, i2c[i].bus_id, runner));
        }
    }
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (spi[i].used) {
            keepFirst(releaseSPI(spi, *phys, spi[i].bus_id, runner));
        }
    }
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (uart[i].used) {
            keepFirst(releaseUART(uart, *phys, uart[i].bus_id, runner));
        }
    }
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (i2s[i].used) {
            keepFirst(releaseI2S(i2s, *phys, i2s[i].bus_id, runner));
        }
    }
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (pdm[i].used) {
            keepFirst(releasePDM(pdm, *phys, pdm[i].bus_id, runner));
        }
    }
    return first;
}

spi::MasterAccessor* ServerBusPool::findSPIAccessor(uint8_t bus_id) const
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (spi[i].used && spi[i].bus_id == bus_id) {
            return spi[i].acc;
        }
    }
    return nullptr;
}

result_t<void> ServerBusPool::handler(void* ctx, bool create, types::bus_kind_t kind, uint8_t bus_id,
                                      data::ConstDataSpan pin_config)
{
    auto* pool = static_cast<ServerBusPool*>(ctx);
    if (pool == nullptr || pool->server == nullptr) {
        return m5::stl::make_unexpected(error_t::INVALID_STATE);
    }
    if (pool->phys == nullptr) {
        return m5::stl::make_unexpected(error_t::INVALID_STATE);
    }
    M5HAL_DIAG("bus %s kind=%u bus_id=%u", create ? "create" : "release", static_cast<unsigned>(kind),
               static_cast<unsigned>(bus_id));
    if (create) {
        switch (kind) {
            case types::bus_kind_t::I2C:
                return createI2C(pool->i2c, *pool->phys, bus_id, pin_config, *pool->server, pool->pins_claimed_fn,
                                 pool->pins_claimed_ctx);
            case types::bus_kind_t::SPI:
                return createSPI(pool->spi, *pool->phys, bus_id, pin_config, *pool->server, pool->pins_claimed_fn,
                                 pool->pins_claimed_ctx);
            case types::bus_kind_t::UART:
                return createUART(pool->uart, *pool->phys, bus_id, pin_config, *pool->server, pool->pins_claimed_fn,
                                  pool->pins_claimed_ctx);
            case types::bus_kind_t::I2S:
                return createI2S(pool->i2s, *pool->phys, bus_id, pin_config, *pool->server, pool->pins_claimed_fn,
                                 pool->pins_claimed_ctx);
            case types::bus_kind_t::PDM:
                return createPDM(pool->pdm, *pool->phys, bus_id, pin_config, *pool->server, pool->pins_claimed_fn,
                                 pool->pins_claimed_ctx);
            default:
                return m5::stl::make_unexpected(error_t::INVALID_ARGUMENT);
        }
    }
    auto& runner = pool->server->runner();
    switch (kind) {
        case types::bus_kind_t::I2C:
            return releaseI2C(pool->i2c, *pool->phys, bus_id, runner);
        case types::bus_kind_t::SPI:
            return releaseSPI(pool->spi, *pool->phys, bus_id, runner);
        case types::bus_kind_t::UART:
            return releaseUART(pool->uart, *pool->phys, bus_id, runner);
        case types::bus_kind_t::I2S:
            return releaseI2S(pool->i2s, *pool->phys, bus_id, runner);
        case types::bus_kind_t::PDM:
            return releasePDM(pool->pdm, *pool->phys, bus_id, runner);
        default:
            // Match the create path: a kind this build does not know is a
            // malformed request, not a release that quietly succeeded.
            return m5::stl::make_unexpected(error_t::INVALID_ARGUMENT);
    }
}

}  // namespace m5::hal::v2::remote

#undef M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_
#undef M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
#undef M5_HAL_REMOTE_SERVER_BUS_POOL_HAS_ACTIVE_PROVIDER_

#endif  // M5_HAL_REMOTE_SERVER_BUS_POOL_INL_
