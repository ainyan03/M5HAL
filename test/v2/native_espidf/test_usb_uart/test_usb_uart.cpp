// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
#include <M5HAL_v2.hpp>
#include "m5_hal/hal/v2/diag.hpp"
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>
#include <string>
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

// Product sources use the native runtime. Only these concrete backends see
// the fake SDK, so their real Bus_streaming inheritance is exercised.
#define ESP_PLATFORM                         1
#define CONFIG_SOC_USB_SERIAL_JTAG_SUPPORTED 1
#define SOC_USB_OTG_SUPPORTED                1
#define CONFIG_TINYUSB_CDC_ENABLED           1
#include "m5_hal/variants/frameworks/espidf/hal/uart/uart.inl"
#include "m5_hal/variants/frameworks/espidf/hal/uart/usb_jtag.inl"
#include "m5_hal/variants/frameworks/espidf/hal/uart/usb_cdc.inl"
#include "m5_hal/variants/frameworks/freertos/hal/runtime/mutex.hpp"
#undef ESP_PLATFORM

namespace {
namespace bus   = m5::hal::v2::bus;
namespace data  = m5::hal::v2::data;
namespace error = m5::hal::v2::error;
template <class Usb>
void checkUsbSingleIo()
{
    Usb backend;
    auto initialized = backend.init();
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    m5::hal::v2::uart::AccessConfig cfg{};
    m5::hal::v2::uart::TxAccessor tx{backend, cfg};
    m5::hal::v2::uart::RxAccessor rx{backend, cfg};
    const uint8_t byte[] = {0x17};
    auto written         = tx.write(data::ConstDataSpan{byte, sizeof(byte)});
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(written.value(), 1u);
    uint8_t read  = 0;
    auto received = rx.read(&read, 1);
    ASSERT_TRUE(received.has_value()) << error::toString(received.error());
    EXPECT_EQ(received.value(), 1u);
    EXPECT_EQ(read, 0x42);
}
TEST(UsbUartEnding, JtagSingleWriteAndReadSucceed)
{
    checkUsbSingleIo<m5::hal::v2::uart::Bus_espidf_usb_jtag>();
}
TEST(UsbUartEnding, CdcSingleWriteAndReadSucceed)
{
    checkUsbSingleIo<m5::hal::v2::uart::Bus_espidf_usb_cdc>();
}
template <class Usb>
void checkUsbCloseDrain(esp_err_t& drain_error, error::error_t expected)
{
    Usb backend;
    auto initialized = backend.init();
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    m5::hal::v2::uart::TxAccessor tx{backend, m5::hal::v2::uart::AccessConfig{}};
    auto begun = tx.beginAccess();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    const uint8_t byte = 0x12;
    auto written       = tx.write(&byte, 1);
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    drain_error = ESP_ERR_TIMEOUT;
    auto ended  = tx.endAccess();
    drain_error = ESP_OK;
    EXPECT_EQ(m5hal_test_support::resultOperation(ended), expected) << m5hal_test_support::resultDescription(ended);
}
TEST(UsbUartEnding, JtagCloseDoesNotInvokeDrain)
{
    checkUsbCloseDrain<m5::hal::v2::uart::Bus_espidf_usb_jtag>(m5hal_fake_usb_drain_error, error::error_t::OK);
}
TEST(UsbUartEnding, CdcCloseReportsDrainAfterAcceptedWrite)
{
    checkUsbCloseDrain<m5::hal::v2::uart::Bus_espidf_usb_cdc>(m5hal_fake_cdc_drain_error,
                                                              error::error_t::TIMEOUT_ERROR);
}

TEST(UsbUartEnding, CdcEmptyAccessDoesNotRepeatPreviousDrainFailure)
{
    using namespace m5::hal::v2;
    uart::Bus_espidf_usb_cdc backend;
    auto initialized = backend.init();
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    uart::TxAccessor first{backend, uart::AccessConfig{}};
    uart::TxAccessor next{backend, uart::AccessConfig{}};
    auto begun = first.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    const uint8_t byte = 0x42;
    auto written       = first.write(&byte, 1);
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    m5hal_fake_cdc_drain_error = ESP_ERR_TIMEOUT;
    auto failed                = first.endAccess();
    auto reopened              = next.beginAccess(bus::WaitFor::ms(0));
    auto empty                 = next.endAccess();
    m5hal_fake_cdc_drain_error = ESP_OK;
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(reopened.has_value()) << error::toString(reopened.error());
    EXPECT_TRUE(empty.has_value()) << error::toString(empty.error());
}

template <class Backend>
void rejectUartReconfigure(Backend& backend)
{
    using namespace m5::hal::v2;
    uart::RxAccessor rx{backend, uart::AccessConfig{}};
    uart::TxAccessor tx{backend, uart::AccessConfig{}.setBaudRate(9600)};
    auto read = rx.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(read.has_value()) << error::toString(read.error());
    auto rejected = tx.beginAccess(bus::WaitFor::ms(0));
    ASSERT_FALSE(rejected.has_value());
    ASSERT_EQ(rejected.error(), error::error_t::BUSY);
    auto ended = rx.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
}

struct UartDiagnosticObservation {
    void* bus;
    uint32_t (*readSkips)(void* bus);
    unsigned calls = 0;
    uint32_t skips = 0;
    std::string message;
};
UartDiagnosticObservation* uart_diagnostic = nullptr;

template <class Backend>
void checkUartDiagnostic(Backend& backend)
{
    using namespace m5::hal::v2;
    static_assert(M5HAL_CONFIG_DIAG == 1, "The real diagnostic call must be enabled");
    UartDiagnosticObservation observed{
        &backend, [](void* bus) { return static_cast<Backend*>(bus)->reconfigSkips(); }, 0, 0, {}};
    uart_diagnostic = &observed;
    diag::setSink([](const char*, int, const char*, const char* format, va_list args) {
        char message[100]{};
        std::vsnprintf(message, sizeof(message), format, args);
        uart_diagnostic->message = message;
        uart_diagnostic->skips   = uart_diagnostic->readSkips(uart_diagnostic->bus);
        ++uart_diagnostic->calls;
    });
    rejectUartReconfigure(backend);
    diag::setSink(nullptr);
    uart_diagnostic = nullptr;
    EXPECT_EQ(observed.calls, 1u);
    EXPECT_EQ(observed.skips, 1u);
    EXPECT_EQ(observed.message, "uart reconfig rejected: opposite channel busy (skips=1)");
}

TEST(EspIdfUart, ReconfigureDiagnosticCanReadTheNonzeroCounter)
{
    using namespace m5::hal::v2;
    uart::Bus_espidf backend;
    auto initialized = backend.init(uart::BusConfig{});
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    checkUartDiagnostic(backend);
}

TEST(PosixUart, ReconfigureDiagnosticCanReadTheNonzeroCounter)
{
    using namespace m5::hal::v2;
    struct Terminal {
        int master = ::posix_openpt(O_RDWR | O_NOCTTY);
        ~Terminal()
        {
            if (master >= 0) ::close(master);
        }
    } terminal;
    ASSERT_GE(terminal.master, 0);
    ASSERT_EQ(::grantpt(terminal.master), 0);
    ASSERT_EQ(::unlockpt(terminal.master), 0);
    const auto* path = ::ptsname(terminal.master);
    ASSERT_NE(path, nullptr);
    uart::Bus_posix backend;
    auto initialized = backend.init(uart::BusConfig{}, native::managed(uart::NativePath{path}));
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    checkUartDiagnostic(backend);
}

TEST(EspIdfUart, InstallErrorHandlerCanReadDiagnostics)
{
    using namespace m5::hal::v2;
    uart::Bus_espidf backend;
    auto first = backend.init(uart::BusConfig{});
    ASSERT_TRUE(first.has_value()) << error::toString(first.error());
    ASSERT_NO_FATAL_FAILURE(rejectUartReconfigure(backend));
    auto closed = backend.close();
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    struct Observation {
        uart::Bus_espidf* bus;
        unsigned calls      = 0;
        uint32_t skips      = 0;
        log::Level severity = log::Level::None;
    } observed{&backend};
    const auto previous = log::level();
    console::setOutput([](const uint8_t*, size_t, void*) {});
    log::setLevel(log::Level::Warn);
    log::setRecordHandler(
        [](const log::Record& record, void* context) {
            auto& observation = *static_cast<Observation*>(context);
            ++observation.calls;
            observation.severity = record.level;
            observation.skips    = observation.bus->reconfigSkips();
        },
        &observed);
    m5hal_hostharness::uartInstallStatus = ESP_ERR_NO_MEM;
    auto initialized                     = backend.init(uart::BusConfig{});
    m5hal_hostharness::uartInstallStatus = ESP_OK;
    log::setRecordHandler(nullptr);
    log::setLevel(previous);
    console::end();
    ASSERT_FALSE(initialized.has_value());
    EXPECT_EQ(initialized.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(observed.calls, 1u);
    EXPECT_EQ(observed.skips, 1u);
    EXPECT_EQ(observed.severity, log::Level::Error);
}

TEST(FreeRtosMutexWait, AddsTickPhaseMarginToFiniteWait)
{
    namespace rt = m5::variants::frameworks::freertos::hal::v2::runtime;
    for (auto item : {std::make_pair(0u, 0u), std::make_pair(1u, 2u), std::make_pair(10u, 2u), std::make_pair(11u, 3u),
                      std::make_pair(UINT32_MAX, static_cast<uint32_t>(portMAX_DELAY))}) {
        rt::Mutex mutex;
        auto locked = mutex.lock(item.first);
        ASSERT_TRUE(locked.has_value()) << error::toString(locked.error());
        EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, item.second);
        auto unlocked = mutex.unlock();
        ASSERT_TRUE(unlocked.has_value()) << error::toString(unlocked.error());
    }
}

}  // namespace
TEST(FreeRtosTimeoutWait, MillisecondVendorBudgetCoversRoundingAndPhase)
{
    namespace detail = m5::hal::v2::detail;
    static_assert(configTICK_RATE_HZ == 100);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(1), 20u);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(10), 20u);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(11), 30u);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(0), 0u);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(UINT32_MAX), UINT32_MAX);
    EXPECT_EQ(detail::timeoutMsWithTickPhase(UINT32_MAX - 1).error(), m5::hal::v2::error::error_t::UNSUPPORTED);
}

TEST(FreeRtosTimeoutWait, RemainingIntervalCoversRoundingAndCurrentTickPhase)
{
    namespace detail = m5::hal::v2::detail;
    static_assert(configTICK_RATE_HZ == 100);
    for (auto value : {1u, 5u, 9u, 10u}) {
        auto ticks = detail::timeoutMsToTicks(value);
        ASSERT_TRUE(ticks.has_value()) << m5::hal::v2::error::toString(ticks.error());
        EXPECT_EQ(*ticks, 2u);
    }
    EXPECT_EQ(*detail::timeoutMsToTicks(11), 3u);
    EXPECT_EQ(*detail::timeoutMsToTicks(0), 0u);
    EXPECT_EQ(*detail::timeoutMsToTicks(UINT32_MAX), portMAX_DELAY);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
