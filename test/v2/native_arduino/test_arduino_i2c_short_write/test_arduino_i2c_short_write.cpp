// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
// Host regression harness for the unmodified Arduino TwoWire I2C backend.

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

// Keep the native product TU and this TU on the same POSIX runtime/layout.
// Arduino is enabled only after the public native types have been declared;
// the include below then compiles the real Arduino I2C backend body against
// the fake Arduino-ESP32 Wire surface.
#include <M5HAL_v2.hpp>

#define ARDUINO 10819
#if !defined(M5HAL_TEST_NO_WIRE_TIMEOUT)
#define ESP_PLATFORM      1
#define I2C_BUFFER_LENGTH 128
#if defined(M5HAL_TEST_ARDUINO_ESP32_3_1)
#define CONFIG_IDF_TARGET_ESP32S2 1
#define SOC_I2C_SUPPORT_APB       1
#else
#define CONFIG_IDF_TARGET_ESP32S3 1
#if defined(M5HAL_TEST_ARDUINO_ESP32_LEGACY_I2C)
#define SOC_I2C_SUPPORT_XTAL 1
#endif
#endif
#else
#define ARDUINO_ARCH_SAMD 1
#endif
#include "m5_hal/variants/frameworks/arduino/hal/i2c/i2c.inl"
#if defined(M5HAL_TEST_NO_WIRE_TIMEOUT)
#include "m5_hal/variants/frameworks/arduino/hal/gpio/gpio.hpp"
#endif

#include <array>
#include <cstddef>
#include <cstdint>
#include <chrono>
#include <thread>
#include <functional>

namespace {

#if defined(M5HAL_TEST_NO_WIRE_TIMEOUT)
TEST(ArduinoGpio, EmulatedOpenDrainReleasesHighAndOnlyDrivesLow)
{
    using namespace m5::hal::v2;
    using namespace m5hal_hostharness;
    gpio::Port_arduino port;
    constexpr uint8_t pin_number = 5;
    auto pin                     = port.getPin(pin_number);
    // Previous output latch is high; the first low must clear it before
    // enabling output, or the core would briefly drive the line high.
    gpioLatch[pin_number] = HIGH;
    enabledHighOutput     = false;
    auto configured       = pin.setMode(types::gpio_mode_t::OutputOpenDrain);
    ASSERT_TRUE(configured.has_value()) << error::toString(configured.error());
    EXPECT_EQ(gpioMode[pin_number], INPUT);
    pin.writeLow();
    EXPECT_EQ(gpioMode[pin_number], OUTPUT);
    EXPECT_EQ(gpioLatch[pin_number], LOW);
    EXPECT_FALSE(pin.read());
    pin.writeHigh();
    EXPECT_EQ(gpioMode[pin_number], INPUT);
    EXPECT_TRUE(pin.read());
    EXPECT_FALSE(enabledHighOutput);
}

TEST(ArduinoGpio, RejectsOutOfRangeOpenDrainStateIndex)
{
    using namespace m5::hal::v2;
    struct Port : gpio::Port_arduino {
        using Port_arduino::_setPinModeEncoded;
        using Port_arduino::_writePinEncoded;
    } port;
    const auto invalid = port._setPinModeEncoded(Port::kWidth, types::gpio_mode_t::OutputOpenDrain);
    ASSERT_FALSE(invalid.has_value());
    EXPECT_EQ(invalid.error(), error::error_t::INVALID_ARGUMENT);

    constexpr uint8_t pin_number = 0;
    auto pin                     = port.getPin(pin_number);
    const auto mode              = pin.setMode(types::gpio_mode_t::OutputOpenDrain);
    ASSERT_TRUE(mode.has_value()) << error::toString(mode.error());
    pin.writeLow();
    port._writePinEncoded(uint32_t{UINT8_MAX} + 1, true);
    EXPECT_EQ(m5hal_hostharness::gpioMode[pin_number], OUTPUT);
    EXPECT_EQ(m5hal_hostharness::gpioLatch[pin_number], LOW);
}
#endif

enum class ShortWriteCall : uint8_t { None, First, Second };

struct WireTrace {
    ShortWriteCall short_write = ShortWriteCall::None;
    size_t begin_transmission_calls{};
    size_t write_calls{};
    size_t end_transmission_calls{};
    size_t set_clock_calls{};
    size_t set_timeout_calls{};
    uint8_t address{};
    bool send_stop{};
    std::function<void()> end_hook;
    bool pending_nonstop                   = false;
    bool stale_pending                     = false;
    uint16_t wire_timeout_ms               = 0;
    uint32_t degradations_at_wire          = 0;
    ::m5::hal::v2::i2c::IBus* observed_bus = nullptr;
    size_t request_calls{};
    uint32_t clock_hz{};
    uint16_t timeout_ms{};
    std::array<size_t, 2> write_sizes{};
};

WireTrace trace;

void resetTrace()
{
    trace = {};
}

namespace i2c    = ::m5::hal::v2::i2c;
namespace data   = ::m5::hal::v2::data;
namespace error  = ::m5::hal::v2::error;
namespace native = ::m5::hal::v2::native;

struct InspectableMasterAccessor : public i2c::MasterAccessor {
    using i2c::MasterAccessor::MasterAccessor;
    const ::m5::hal::v2::bus::EndResult& accessEnding() const
    {
        return _access_ending;
    }
};

struct Harness {
    TwoWire wire;
    i2c::Bus_arduino bus;
    i2c::IBusConfig bus_config;
    i2c::MasterAccessConfig access_config{};

    Harness()
    {
        resetTrace();
        bus_config.pin_sda    = 21;
        bus_config.pin_scl    = 22;
        access_config.address = 0x3C;
        access_config.freq    = 400000;
    }

    void init()
    {
        auto initialized = bus.init(bus_config, native::borrowed(wire));
        ASSERT_TRUE(initialized.has_value()) << "err=" << error::toString(initialized.error());
    }
};

TEST(ArduinoI2CConfig, ExplicitWiringRequiresBothPins)
{
    Harness harness;
    auto result = harness.bus.init(i2c::IBusConfig{}.setPinScl(22));
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(trace.begin_transmission_calls, 0u);
}

TEST(ArduinoI2CTimeout, FixedVendorDeadlineDegradesButExplicitStallExcessIsRejected)
{
    namespace bus = m5::hal::v2::bus;
    Harness harness;
    harness.init();
    for (bus::Wait wait : {bus::Wait{bus::WaitForever{}}, bus::Wait{bus::WaitFor::ms(70000)}}) {
        i2c::MasterAccessConfig cfg;
        cfg.lock_wait = wait;
        InspectableMasterAccessor accessor{harness.bus, cfg};
        const auto before = harness.bus.timeoutDegradations();
        auto result       = accessor.probe();
        ASSERT_TRUE(m5hal_test_support::resultCompleted(result)) << m5hal_test_support::resultDescription(result);
        EXPECT_EQ(harness.bus.timeoutDegradations(), before + 1);
#if !defined(M5HAL_TEST_NO_WIRE_TIMEOUT)
        EXPECT_EQ(trace.wire_timeout_ms, 65535u);
        EXPECT_EQ(harness.wire.getTimeOut(), 50u);
#endif
    }
    // Borrowed hardware timer is opaque: every explicit ordinary-transfer
    // guarantee rejects, while the independent probe ignores that setting.
    i2c::MasterAccessConfig cfg{};
    for (auto stall : {bus::WaitFor::us(0), bus::WaitFor::us(1), bus::WaitFor::ms(65536)}) {
        cfg.stall_limit = stall;
        InspectableMasterAccessor accessor{harness.bus, cfg};
        auto explicit_transfer = accessor.write(data::ConstDataSpan{});
        EXPECT_EQ(m5hal_test_support::resultOperation(explicit_transfer), error::error_t::UNSUPPORTED);
        EXPECT_EQ(accessor.accessEnding().ending(), bus::EndState::NotRun);
        auto probe = accessor.probe();
        ASSERT_TRUE(m5hal_test_support::resultCompleted(probe)) << m5hal_test_support::resultDescription(probe);
    }
    EXPECT_FALSE(harness.bus.maxStallLimit().has_value());
}

TEST(ArduinoI2CTimeout, ZeroLockWaitStillAllowsImmediateProbe)
{
    namespace bus = m5::hal::v2::bus;
    Harness harness;
    harness.init();
    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    ASSERT_TRUE(accessor.beginAccess(bus::WaitFor::us(0)).has_value());
    auto result = accessor.probe();
    ASSERT_TRUE(result.has_value()) << error::toString(result.error());
    EXPECT_EQ(trace.begin_transmission_calls, 1u);
    EXPECT_EQ(trace.end_transmission_calls, 1u);
    EXPECT_EQ(harness.bus.timeoutDegradations(), 1u);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(ArduinoI2CTimeout, FixedVendorDeadlineCountsDegradation)
{
    Harness harness;
    harness.init();
    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    auto result = accessor.probe();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(result)) << m5hal_test_support::resultDescription(result);
    EXPECT_EQ(harness.bus.timeoutDegradations(), 1u);
}

class InspectableAccessor : public i2c::MasterAccessor {
public:
    using i2c::MasterAccessor::MasterAccessor;
    const ::m5::hal::v2::bus::EndResult& accessEnding() const
    {
        return _access_ending;
    }
    ::m5::hal::v2::bus::OperationContext<i2c::MasterAccessConfig>& context()
    {
        return _context;
    }
};

TEST(ArduinoI2CTimeout, RepeatedStartFinishesReadAndStopAfterIntervalExpires)
{
    Harness h;
    h.init();
    InspectableAccessor accessor{h.bus, h.access_config};
    auto begun = accessor.beginAccess(::m5::hal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    accessor.context().runtime.budget = ::m5::hal::v2::bus::WaitFor::ms(100);
    trace.end_hook                    = [&] { accessor.context().runtime.started_us -= 1000000; };
    uint8_t received                  = 0;
    auto result                       = accessor.readRegister(0x12, &received, 1);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(result)) << m5hal_test_support::resultDescription(result);
    EXPECT_EQ(trace.request_calls, 1u);
    EXPECT_FALSE(trace.pending_nonstop);
    auto ended = accessor.endAccess();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(ended)) << m5hal_test_support::resultDescription(ended);
    trace.end_hook = {};
    auto next      = accessor.write(data::ConstDataSpan{});
    EXPECT_TRUE(m5hal_test_support::resultCompleted(next)) << m5hal_test_support::resultDescription(next);
    EXPECT_FALSE(trace.stale_pending);
    EXPECT_EQ(h.bus.timeoutDegradations(), 2u);
#if !defined(M5HAL_TEST_NO_WIRE_TIMEOUT)
    EXPECT_EQ(h.wire.getTimeOut(), 50u);
#endif
}

TEST(ArduinoI2CTimeout, StopSeparatedReadFinishesAfterProtocolAdmissionExpires)
{
    Harness h;
    h.init();
    h.access_config.use_restart = false;
    InspectableAccessor accessor{h.bus, h.access_config};
    auto begun = accessor.beginAccess(::m5::hal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    accessor.context().runtime.budget = ::m5::hal::v2::bus::WaitFor::ms(100);
    trace.end_hook                    = [&] { accessor.context().runtime.started_us -= 1000000; };
    uint8_t received                  = 0;
    auto result                       = accessor.readRegister(0x12, &received, 1);
    ASSERT_TRUE(result.has_value()) << error::toString(result.error());
    EXPECT_EQ(accessor.accessEnding().ending(), ::m5::hal::v2::bus::EndState::Released);
    EXPECT_EQ(trace.request_calls, 1u);
    EXPECT_FALSE(trace.pending_nonstop);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

#if defined(M5HAL_TEST_ARDUINO_ESP32_3_1)
TEST(ArduinoI2CTimeout, LegacyOwnedTimerUsesCurrentApbAndRestoresDefaultOnSharedWire)
{
    namespace bus = ::m5::hal::v2::bus;
    using m5hal_hostharness::i2cMaster;
    Harness h;
    i2c::Bus_arduino other_bus;
    i2cMaster        = {};
    i2cMaster.apb_hz = 40000000;
    auto initialized = h.bus.init(h.bus_config);
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    auto other_initialized = other_bus.init(h.bus_config);
    ASSERT_TRUE(other_initialized.has_value()) << error::toString(other_initialized.error());
    auto maximum = h.bus.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), 419430u);

    const uint8_t byte = 1;
    const auto write   = [&](i2c::Bus_arduino& target, std::optional<bus::WaitFor> stall) {
        auto cfg        = h.access_config;
        cfg.stall_limit = stall;
        InspectableMasterAccessor accessor{target, cfg};
        auto result = accessor.write(data::ConstDataSpan{&byte, 1});
        EXPECT_TRUE(m5hal_test_support::resultCompleted(result)) << m5hal_test_support::resultDescription(result);
    };
    write(h.bus, std::nullopt);
    EXPECT_EQ(i2cMaster.stall_register, 1400000u);

    i2cMaster.apb_hz = 80000000;
    maximum          = h.bus.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), 209715u);
    write(h.bus, std::nullopt);
    EXPECT_EQ(i2cMaster.stall_register, 2800000u);
    write(other_bus, bus::WaitFor::ms(10));
    EXPECT_EQ(i2cMaster.stall_register, 800000u);
    write(h.bus, std::nullopt);
    EXPECT_EQ(i2cMaster.stall_register, 2800000u);
    EXPECT_EQ(trace.end_transmission_calls, 4u);
}
#elif defined(M5HAL_TEST_ARDUINO_ESP32_LEGACY_I2C)
TEST(ArduinoI2CTimeout, LegacyOwnedTimerProgramsEachLimit)
{
    namespace bus = ::m5::hal::v2::bus;
    using m5hal_hostharness::i2cMaster;
    Harness h;
    i2cMaster        = {};
    auto initialized = h.bus.init(h.bus_config);
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    auto maximum = h.bus.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), 53687091u);

    const uint8_t byte = 1;
    const auto write   = [&](std::optional<bus::WaitFor> stall) {
        auto cfg        = h.access_config;
        cfg.stall_limit = stall;
        InspectableMasterAccessor accessor{h.bus, cfg};
        return accessor.write(data::ConstDataSpan{&byte, 1});
    };
    auto explicit_limit = write(bus::WaitFor::ms(10));
    ASSERT_TRUE(m5hal_test_support::resultCompleted(explicit_limit))
        << m5hal_test_support::resultDescription(explicit_limit);
    ASSERT_EQ(i2cMaster.stall_settings.size(), 1u);
    EXPECT_EQ(i2cMaster.stall_settings.back(), 19u);

    h.access_config.stall_limit = bus::WaitFor::us(0);
    InspectableMasterAccessor accessor{h.bus, h.access_config};
    auto probed = accessor.probe();
    ASSERT_TRUE(probed.has_value()) << error::toString(probed.error());
    ASSERT_EQ(i2cMaster.stall_settings.size(), 2u);
    EXPECT_EQ(i2cMaster.stall_settings.back(), 21u);

    auto omitted = write(std::nullopt);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(omitted)) << m5hal_test_support::resultDescription(omitted);
    EXPECT_EQ(i2cMaster.stall_settings.size(), 3u);
    h.access_config.freq = 100000;
    auto changed_clock   = write(std::nullopt);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(changed_clock))
        << m5hal_test_support::resultDescription(changed_clock);
    EXPECT_EQ(trace.set_clock_calls, 2u);
    ASSERT_EQ(i2cMaster.stall_settings.size(), 4u);
    EXPECT_EQ(i2cMaster.stall_register, 21u);
    EXPECT_EQ(m5hal_test_support::resultOperation(write(bus::WaitFor::us(maximum->microseconds() + 1))),
              error::error_t::UNSUPPORTED);
    EXPECT_EQ(trace.end_transmission_calls, 4u);
    EXPECT_EQ(i2cMaster.stall_settings.size(), 4u);
}
#else
TEST(ArduinoI2CTimeout, FixedOwnedTimerAcceptsEqualityCountsTighterRequestAndRejectsAboveH)
{
    namespace bus = ::m5::hal::v2::bus;
    Harness h;
    auto initialized = h.bus.init(h.bus_config);
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    auto maximum = h.bus.maxStallLimit();
#if defined(M5HAL_TEST_NO_WIRE_TIMEOUT)
    EXPECT_FALSE(maximum.has_value());
    h.access_config.stall_limit = bus::WaitFor::us(1);
    InspectableMasterAccessor accessor{h.bus, h.access_config};
    auto rejected = accessor.write(data::ConstDataSpan{});
    EXPECT_EQ(m5hal_test_support::resultOperation(rejected), error::error_t::UNSUPPORTED);
    EXPECT_EQ(trace.end_transmission_calls, 0u);
    return;
#else
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), 3276u);
    const uint8_t byte = 1;
    for (auto stall : {bus::WaitFor::us(3276), bus::WaitFor::us(1000)}) {
        h.access_config.stall_limit = stall;
        InspectableMasterAccessor accessor{h.bus, h.access_config};
        auto result = accessor.write(data::ConstDataSpan{&byte, 1});
        ASSERT_TRUE(m5hal_test_support::resultCompleted(result)) << m5hal_test_support::resultDescription(result);
    }
    EXPECT_EQ(h.bus.timeoutDegradations(), 2u);
    const auto before = trace.end_transmission_calls;
    for (auto stall : {bus::WaitFor::us(0), bus::WaitFor::us(3277), bus::WaitFor::ms(60000)}) {
        h.access_config.stall_limit = stall;
        InspectableMasterAccessor accessor{h.bus, h.access_config};
        auto result = accessor.write(data::ConstDataSpan{&byte, 1});
        EXPECT_EQ(m5hal_test_support::resultOperation(result), error::error_t::UNSUPPORTED);
        EXPECT_EQ(accessor.accessEnding().ending(), bus::EndState::NotRun);
    }
    EXPECT_EQ(trace.end_transmission_calls, before);
#endif
}
#endif

// Select the same native provider that an Arduino build's BusView selects;
// the host product runtime remains POSIX. Registry, facade and provider are real.
struct ArduinoTraits : i2c::BusTraits {
    template <class Policy>
    using NativeProvider = i2c::NativeProvider_arduino<Policy>;
};
struct ArduinoView : ::m5::hal::v2::bus::BusViewCore<ArduinoTraits> {
    using ::m5::hal::v2::bus::BusViewCore<ArduinoTraits>::BusViewCore;
    ~ArduinoView() = default;
};
TEST(ArduinoI2CTimeout, AcquireFacadeExposesCounterBeforeNativeCallOncePerTransaction)
{
    namespace bus = ::m5::hal::v2::bus;
    Harness h;
    ::m5::hal::v2::ResourceDomain domain;
    bus::LocalBackend local{domain};
    ArduinoView view{&local};
    auto acquired = view.acquire(h.bus_config, native::borrowed(h.wire));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    i2c::IBus* facade  = acquired->get();
    trace.observed_bus = facade;
    InspectableMasterAccessor accessor{*facade, h.access_config};
    uint8_t received = 0;
    auto result      = accessor.readRegister(0x12, &received, 1);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(result)) << m5hal_test_support::resultDescription(result);
    EXPECT_EQ(facade->timeoutDegradations(), 1u);
    EXPECT_EQ(trace.degradations_at_wire, 1u);
    EXPECT_FALSE(trace.pending_nonstop);
}

TEST(ArduinoI2CShortWrite, PrefixShortReturnsBufferOverflowWithoutEndTransmission)
{
    Harness harness;
    harness.init();
    trace.short_write = ShortWriteCall::First;

    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    auto begun = accessor.beginAccess(::m5::hal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());

    const uint8_t payload[]{0xA1, 0xB2, 0xC3};
    auto transferred = accessor.transfer(i2c::TransferDesc{uint16_t{0x1234}},
                                         data::ConstDataSpan{payload, sizeof(payload)}, data::DataSpan{});
    ASSERT_FALSE(m5hal_test_support::resultCompleted(transferred));
    EXPECT_EQ(m5hal_test_support::resultError(transferred), error::error_t::BUFFER_OVERFLOW);
    EXPECT_EQ(trace.begin_transmission_calls, size_t{1});
    EXPECT_EQ(trace.write_calls, size_t{1});
    EXPECT_EQ(trace.end_transmission_calls, size_t{0});

    auto ended = accessor.endAccess();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(ended)) << m5hal_test_support::resultDescription(ended);
}

TEST(ArduinoI2CShortWrite, PayloadShortReturnsBufferOverflowWithoutEndTransmission)
{
    Harness harness;
    harness.init();
    trace.short_write = ShortWriteCall::Second;

    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    auto begun = accessor.beginAccess(::m5::hal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());

    const uint8_t payload[]{0xA1, 0xB2, 0xC3};
    auto transferred = accessor.transfer(i2c::TransferDesc{uint8_t{0x42}},
                                         data::ConstDataSpan{payload, sizeof(payload)}, data::DataSpan{});
    ASSERT_FALSE(m5hal_test_support::resultCompleted(transferred));
    EXPECT_EQ(m5hal_test_support::resultError(transferred), error::error_t::BUFFER_OVERFLOW);
    EXPECT_EQ(trace.begin_transmission_calls, size_t{1});
    EXPECT_EQ(trace.write_calls, size_t{2});
    EXPECT_EQ(trace.end_transmission_calls, size_t{0});

    auto ended = accessor.endAccess();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(ended)) << m5hal_test_support::resultDescription(ended);
}

TEST(ArduinoI2CShortWrite, SuccessEndsOnceAndReportsPayloadTotalsAndConfig)
{
    Harness harness;
    harness.init();

    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    auto begun = accessor.beginAccess(::m5::hal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());

    const uint8_t payload[]{0xA1, 0xB2, 0xC3};
    auto transferred = accessor.transfer(i2c::TransferDesc{uint8_t{0x42}},
                                         data::ConstDataSpan{payload, sizeof(payload)}, data::DataSpan{});
    ASSERT_TRUE(m5hal_test_support::resultCompleted(transferred))
        << "err=" << error::toString(m5hal_test_support::resultError(transferred));
    EXPECT_EQ(m5hal_test_support::resultValuePointer(transferred)->tx, sizeof(payload));
    EXPECT_EQ(m5hal_test_support::resultValuePointer(transferred)->rx, size_t{0});
    EXPECT_EQ(trace.begin_transmission_calls, size_t{1});
    EXPECT_EQ(trace.write_calls, size_t{2});
    EXPECT_EQ(trace.write_sizes[0], size_t{1});
    EXPECT_EQ(trace.write_sizes[1], sizeof(payload));
    EXPECT_EQ(trace.end_transmission_calls, size_t{1});
    EXPECT_EQ(trace.address, harness.access_config.address);
    EXPECT_TRUE(trace.send_stop);
    EXPECT_EQ(trace.set_clock_calls, size_t{1});
    EXPECT_EQ(trace.clock_hz, harness.access_config.freq);
#if !defined(M5HAL_TEST_NO_WIRE_TIMEOUT)
    EXPECT_EQ(trace.set_timeout_calls, size_t{2});
    EXPECT_EQ(trace.wire_timeout_ms, 65535u);
    EXPECT_EQ(harness.wire.getTimeOut(), 50u);
#else
    EXPECT_EQ(trace.set_timeout_calls, 0u);
#endif
    EXPECT_EQ(harness.bus.getConfig().pin_sda, harness.bus_config.pin_sda);
    EXPECT_EQ(harness.bus.getConfig().pin_scl, harness.bus_config.pin_scl);

    auto ended = accessor.endAccess();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(ended)) << m5hal_test_support::resultDescription(ended);
}

}  // namespace

TwoWire Wire;

bool TwoWire::begin()
{
    return true;
}

bool TwoWire::begin(int, int, uint32_t)
{
    return true;
}

bool TwoWire::end()
{
    return true;
}

bool TwoWire::setClock(uint32_t frequency)
{
    ++trace.set_clock_calls;
    trace.clock_hz = frequency;
    // The legacy Wire core restores the timer when it changes the clock.
#if defined(M5HAL_TEST_ARDUINO_ESP32_3_1)
    m5hal_hostharness::i2cMaster.stall_register = I2C_TIME_OUT_REG_V;
#elif defined(M5HAL_TEST_ARDUINO_ESP32_LEGACY_I2C)
    m5hal_hostharness::i2cMaster.stall_register = I2C_TIME_OUT_VALUE_V;
#endif
    return true;
}

#if !defined(M5HAL_TEST_NO_WIRE_TIMEOUT)
void TwoWire::setTimeOut(uint16_t timeout_ms)
{
    ++trace.set_timeout_calls;
    _timeout_ms      = timeout_ms;
    trace.timeout_ms = timeout_ms;
}
#endif

void TwoWire::beginTransmission(uint8_t address)
{
    if (trace.pending_nonstop) trace.stale_pending = true;
    ++trace.begin_transmission_calls;
    trace.address = address;
}

size_t TwoWire::write(const uint8_t*, size_t size)
{
    const size_t call = ++trace.write_calls;
    if (call <= trace.write_sizes.size()) {
        trace.write_sizes[call - 1] = size;
    }
    const bool short_write = (trace.short_write == ShortWriteCall::First && call == 1) ||
                             (trace.short_write == ShortWriteCall::Second && call == 2);
    return short_write && size > 0 ? size - 1 : size;
}

uint8_t TwoWire::endTransmission(bool send_stop)
{
    ++trace.end_transmission_calls;
    trace.pending_nonstop = !send_stop;
#if !defined(M5HAL_TEST_NO_WIRE_TIMEOUT)
    trace.wire_timeout_ms = getTimeOut();
#endif
    if (trace.observed_bus) trace.degradations_at_wire = trace.observed_bus->timeoutDegradations();
    if (trace.end_hook) trace.end_hook();
    trace.send_stop = send_stop;
    return 0;
}

size_t TwoWire::requestFrom(uint8_t, size_t size, bool send_stop)
{
    ++trace.request_calls;
    if (send_stop) trace.pending_nonstop = false;
    if (trace.observed_bus) trace.degradations_at_wire = trace.observed_bus->timeoutDegradations();
    return size;
}

int TwoWire::read()
{
    return 0x5a;
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
