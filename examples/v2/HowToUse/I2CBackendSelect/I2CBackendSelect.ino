// SPDX-License-Identifier: MIT
// Choose one acquisition path for an ESP32 wired with SDA=21 and SCL=22.
// Each option uses the same pins, so run only one at a time.

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

#include <M5HAL_v2.hpp>

#if defined(ARDUINO_ARCH_ESP32) && M5HAL_V2_SELECTED_VARIANT_I2C == M5HAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#include <Wire.h>
#endif

namespace m5hal = m5::hal::v2;

enum class Selection { Portable, LogicalSoftware, LogicalHardware, BorrowedWire, DirectEspIdf, DirectSoftware };

constexpr Selection SELECTION = Selection::Portable;
constexpr int PIN_SDA         = 21;
constexpr int PIN_SCL         = 22;
static std::shared_ptr<m5hal::i2c::IBus> active_bus;

static void reportBus()
{
    const bool hardware = active_bus->backendKind() == m5hal::types::BackendKind::Hardware;
    m5hal::console::printf("I2C backend=%s controller=%d\n", hardware ? "hardware" : "software",
                           static_cast<int>(active_bus->controllerId()));
}

static void report(const m5hal::result_t<void>& result)
{
    if (!result.has_value()) {
        m5hal::console::printf("I2C setup failed: %s\n", m5hal::error::toString(result.error()));
        return;
    }
    reportBus();
}

void setup()
{
    (void)m5hal::console::begin();
    auto& hal = m5hal::M5_Hal;
    auto cfg  = m5hal::i2c::BusConfig{}.setPinSda(PIN_SDA).setPinScl(PIN_SCL);

    switch (SELECTION) {
        case Selection::Portable: {
            // Use the provider selected when compiling M5HAL (normally Arduino on Arduino-ESP32).
            // -DM5HAL_CONFIG_VARIANT_I2C=M5HAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
            // selects software for portable acquisition and changes which native
            // policies are offered. Logical allocation and direct construction
            // can still use the ESP-IDF controller.
            auto bus = hal.I2C.acquire(cfg);
            if (!bus.has_value()) {
                report(m5::stl::make_unexpected(bus.error()));
                return;
            }
            active_bus = std::move(bus.value());
            report({});
            return;
        }
        case Selection::LogicalSoftware:
        case Selection::LogicalHardware: {
            // Select per bus. software() keeps bit-bang. requireHardware()
            // needs an ESP-IDF controller and can fail at commit.
            auto intent =
                SELECTION == Selection::LogicalSoftware ? m5hal::i2c::software() : m5hal::i2c::requireHardware();
            auto logical = m5hal::i2c::LogicalBusConfig{}.setPinSda(PIN_SDA).setPinScl(PIN_SCL).setIntent(intent);
            auto bus     = hal.I2C.acquire(logical);
            if (!bus.has_value()) {
                report(m5::stl::make_unexpected(bus.error()));
                return;
            }
            auto committed = hal.I2C.commitBuses(m5hal::bus::WaitFor::ms(1000));
            if (committed.has_value()) {
                active_bus = std::move(bus.value());
            }
            report(committed);
            return;
        }
        case Selection::BorrowedWire: {
#if defined(ARDUINO_ARCH_ESP32) && M5HAL_V2_SELECTED_VARIANT_I2C == M5HAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
            // The Arduino provider uses this Wire object. The sketch starts and owns it.
            if (!Wire.begin(PIN_SDA, PIN_SCL)) {
                report(m5::stl::make_unexpected(m5hal::error::error_t::IO_ERROR));
                return;
            }
            auto bus = hal.I2C.acquire(cfg, m5hal::native::borrowed(Wire));
            if (!bus.has_value()) {
                report(m5::stl::make_unexpected(bus.error()));
                return;
            }
            active_bus = std::move(bus.value());
            report({});
#else
            report(m5::stl::make_unexpected(m5hal::error::error_t::UNSUPPORTED));
#endif
            return;
        }
        case Selection::DirectEspIdf: {
#if defined(ESP_PLATFORM) && M5HAL_ESPIDF_I2C_HAS_MASTER
            // Create the ESP-IDF hardware implementation directly.
            auto bus         = std::make_shared<m5hal::i2c::Bus_espidf>();
            auto initialized = bus->init(cfg);
            if (initialized.has_value()) {
                active_bus = std::move(bus);
            }
            report(initialized);
#else
            report(m5::stl::make_unexpected(m5hal::error::error_t::UNSUPPORTED));
#endif
            return;
        }
        case Selection::DirectSoftware: {
            // Create the bit-bang implementation directly and supply its GPIO/runtime resources.
            auto bus = std::make_shared<m5hal::i2c::Bus_software>();
            bus->bindLocalResources(hal.resourceDomain().localResources());
            auto initialized = bus->init(cfg);
            if (initialized.has_value()) {
                active_bus = std::move(bus);
            }
            report(initialized);
            return;
        }
    }
}

void loop()
{
    m5hal::runtime::delayMs(1000);
}

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
extern "C" {
void loopTask(void*)
{
    setup();
    for (;;) {
        loop();
    }
}

void app_main()
{
    constexpr auto loop_core = portNUM_PROCESSORS > 1 ? 1 : 0;
    if (xTaskCreatePinnedToCore(loopTask, "loopTask", 8192, nullptr, 1, nullptr, loop_core) != pdPASS) {
        (void)m5hal::console::begin();
        report(m5::stl::make_unexpected(m5hal::error::error_t::OUT_OF_RESOURCE));
    }
}
}
#elif M5HAL_FRAMEWORK_HAS_POSIX
int main()
{
    setup();
    for (;;) {
        loop();
    }
}
#endif
