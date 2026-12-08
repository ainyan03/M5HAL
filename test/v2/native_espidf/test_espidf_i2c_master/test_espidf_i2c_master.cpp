// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <M5HAL_v2.hpp>
#include "m5_hal/variants/frameworks/espidf/detail/espidf_version.hpp"
#include <soc/soc_caps.h>

// Only the real master backend is compiled against this SDK edge. Gen4 models
// classic ESP32/APB; gen5 models ESP32-C2/XTAL (a real master-only SoC).
#define ESP_IDF_VERSION_VAL(major, minor, patch) ((major) * 10000 + (minor) * 100 + (patch))
#define ESP_PLATFORM                             1
#undef M5HAL_ESPIDF_I2C_HAS_MASTER
#undef M5HAL_ESPIDF_I2C_HAS_MASTER_GEN4
#undef M5HAL_ESPIDF_I2C_HAS_MASTER_GEN5
#undef M5HAL_ESPIDF_I2C_LP_POOL
#define M5HAL_ESPIDF_I2C_HAS_MASTER 1
#define M5HAL_ESPIDF_I2C_LP_POOL    0
#if defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4)
#define ESP_IDF_VERSION                  ESP_IDF_VERSION_VAL(4, 4, 5)
#define M5HAL_ESPIDF_I2C_HAS_MASTER_GEN4 1
#define M5HAL_ESPIDF_I2C_HAS_MASTER_GEN5 0
#if defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4_C3)
#define CONFIG_IDF_TARGET_ESP32C3 1
#define SOC_I2C_SUPPORT_XTAL      1
#elif defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4_XTAL)
#define CONFIG_IDF_TARGET_ESP32S3 1
#define SOC_I2C_SUPPORT_XTAL      1
#else
#define CONFIG_IDF_TARGET_ESP32 1
#define SOC_I2C_SUPPORT_APB     1
#endif
#include "m5_hal/variants/frameworks/espidf/hal/i2c/backend_master_gen4.inl"
#else
#define ESP_IDF_VERSION                  ESP_IDF_VERSION_VAL(5, 5, 0)
#define M5HAL_ESPIDF_I2C_HAS_MASTER_GEN4 0
#define M5HAL_ESPIDF_I2C_HAS_MASTER_GEN5 1
#define CONFIG_IDF_TARGET_ESP32C2        1
#define SOC_I2C_SUPPORT_XTAL             1
#define SOC_I2C_SUPPORT_10BIT_ADDR       1
#undef SOC_I2C_SUPPORT_SLAVE
#undef SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE
#include "m5_hal/variants/frameworks/espidf/hal/i2c/i2c.inl"
#endif
#undef ESP_PLATFORM
#include <i2c_master_trace.hpp>
#include <driver/gpio.h>

namespace {
namespace bus   = m5::hal::v2::bus;
namespace i2c   = m5::hal::v2::i2c;
namespace data  = m5::hal::v2::data;
namespace error = m5::hal::v2::error;
using m5::hal::v2::result_t;
using m5hal_hostharness::i2cMaster;

class InspectableAccessor : public i2c::MasterAccessor {
public:
    using i2c::MasterAccessor::MasterAccessor;
    bus::OperationContext<i2c::MasterAccessConfig>& context()
    {
        return _context;
    }
};
struct Harness {
    i2c::Bus_espidf backend;
    InspectableAccessor accessor;
    static i2c::MasterAccessConfig config()
    {
        i2c::MasterAccessConfig cfg{};
        cfg.address     = 0x3c;
        cfg.use_restart = false;
        return cfg;
    }
    Harness() : accessor{backend, config()}
    {
        i2cMaster                       = {};
        m5hal_hostharness::i2cLineLevel = 1;
        i2c::IBusConfig cfg;
        cfg.pin_scl      = 1;
        cfg.pin_sda      = 2;
        auto initialized = backend.init(cfg);
        EXPECT_TRUE(initialized.has_value()) << error::toString(initialized.error());
        auto begun = accessor.beginAccess(bus::WaitFor::ms(1000));
        EXPECT_TRUE(begun.has_value()) << error::toString(begun.error());
    }
    ~Harness()
    {
        if (accessor.inAccess()) (void)accessor.endAccess();
    }
    auto transfer(bool receive = false)
    {
        static const uint8_t byte = 0x12;
        static uint8_t received;
        return accessor.transfer(i2c::TransferDesc{}, data::ConstDataSpan{&byte, 1},
                                 data::DataSpan{receive ? &received : nullptr, receive ? 1u : 0u});
    }
};

TEST(EspidfI2cMaster, OmittedStallClampsAndExplicitBoundsRejectBeforeWire)
{
    Harness h;
    auto maximum = h.backend.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
#if defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4_XTAL)
    EXPECT_EQ(maximum->microseconds(), 53687091u);
    ASSERT_EQ(i2cMaster.stall_settings.size(), 1u);
    EXPECT_EQ(i2cMaster.stall_settings[0], 21u);
#elif defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4)
    EXPECT_EQ(maximum->microseconds(), 13107u);
    ASSERT_EQ(i2cMaster.stall_settings.size(), 1u);
    EXPECT_EQ(i2cMaster.stall_settings[0], 0xfffffu);
#else
    EXPECT_EQ(maximum->microseconds(), 53687091u);
#endif
    auto omitted = h.transfer();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(omitted))
        << error::toString(m5hal_test_support::resultOperation(omitted));
#if defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN5)
    ASSERT_EQ(i2cMaster.stall_settings.size(), 1u);
    EXPECT_EQ(i2cMaster.stall_settings[0], 35000u);
    ASSERT_EQ(i2cMaster.waits.size(), 1u);
    EXPECT_LT(i2cMaster.waits[0], 5000u);
#else
    EXPECT_EQ(i2cMaster.stall_settings.size(), 1u);
#endif
    h.accessor.context().config.stall_limit = *maximum;
    auto equal                              = h.transfer();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(equal))
        << error::toString(m5hal_test_support::resultOperation(equal));
#if defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN5)
    ASSERT_EQ(i2cMaster.stall_settings.size(), 2u);
    EXPECT_EQ(i2cMaster.stall_settings[1], 53687091u);
#elif defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4_XTAL)
    ASSERT_EQ(i2cMaster.stall_settings.size(), 2u);
    EXPECT_EQ(i2cMaster.stall_settings[1], 31u);
    h.accessor.context().config.stall_limit.reset();
    auto default_again = h.transfer();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(default_again))
        << m5hal_test_support::resultDescription(default_again);
    EXPECT_EQ(i2cMaster.stall_register, 21u);
#endif
    const auto calls = i2cMaster.waits.size();
    for (auto requested :
         {bus::WaitFor::us(0), bus::WaitFor::us(maximum->microseconds() + 1), bus::WaitFor::us(UINT64_MAX)}) {
        h.accessor.context().config.stall_limit = requested;
        auto rejected                           = h.transfer();
        EXPECT_EQ(m5hal_test_support::resultOperation(rejected), error::error_t::UNSUPPORTED);
        EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::NotRun);
        EXPECT_EQ(i2cMaster.waits.size(), calls);
    }
}

TEST(EspidfI2cMaster, IndependentProbeIgnoresTheAccessStallLimit)
{
    Harness h;
#if defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4_XTAL)
    auto maximum = h.backend.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    h.accessor.context().config.stall_limit = *maximum;
    auto configured = h.transfer();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(configured))
        << m5hal_test_support::resultDescription(configured);
    ASSERT_EQ(i2cMaster.stall_settings.size(), 2u);
    EXPECT_EQ(i2cMaster.stall_settings.back(), 31u);
#endif
    h.accessor.context().config.stall_limit = bus::WaitFor::us(0);
    auto probed = h.accessor.probe();
    ASSERT_TRUE(probed.has_value()) << error::toString(probed.error());
#if defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4_XTAL)
    ASSERT_EQ(i2cMaster.stall_settings.size(), 3u);
    EXPECT_EQ(i2cMaster.stall_settings.back(), 21u);
    h.accessor.context().config.stall_limit.reset();
    auto omitted = h.transfer();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(omitted)) << m5hal_test_support::resultDescription(omitted);
    EXPECT_EQ(i2cMaster.stall_settings.size(), 3u);
    EXPECT_EQ(i2cMaster.stall_register, 21u);
#elif defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN5)
    EXPECT_TRUE(i2cMaster.stall_settings.empty());
    ASSERT_EQ(i2cMaster.calls.size(), 1u);
    EXPECT_EQ(i2cMaster.calls[0], "probe");
#endif
}

TEST(EspidfI2cMaster, StopSeparatedReadUsesBackendCompletionPolicy)
{
    Harness h;
    i2cMaster.wire_hook = [&] {
        if (i2cMaster.waits.size() == 1) h.accessor.context().runtime.started_us -= 500000;
    };
    auto result = h.transfer(true);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(result)) << error::toString(m5hal_test_support::resultOperation(result));
    ASSERT_EQ(i2cMaster.waits.size(), 2u);
#if defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4)
    EXPECT_EQ(i2cMaster.waits[0], portMAX_DELAY);
    EXPECT_EQ(i2cMaster.waits[1], portMAX_DELAY);
#else
    EXPECT_EQ(i2cMaster.waits[0], i2cMaster.waits[1]);
    EXPECT_GT(i2cMaster.waits[1], 0);
#endif
}

TEST(EspidfI2cMaster, StartWaitExpiresDuringStopSeparatedTransfer)
{
    Harness h;
    h.accessor.context().runtime.budget = bus::WaitFor::ms(100);
    i2cMaster.wire_hook = [&] { h.accessor.context().runtime.started_us -= 1000000; };
    auto result         = h.transfer(true);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
    EXPECT_TRUE(result.has_value()) << error::toString(result.error());
    EXPECT_EQ(i2cMaster.waits.size(), 2u);
}

TEST(EspidfI2cMaster, ExpiredBeforeFirstPhaseNeverCallsVendor)
{
    Harness h;
    h.accessor.context().runtime.budget = bus::WaitFor::ms(100);
    h.accessor.context().runtime.started_us -= 1000000;
    auto result = h.transfer();
    EXPECT_EQ(m5hal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::NotRun);
    EXPECT_TRUE(i2cMaster.waits.empty());
}

#if defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN5)
TEST(EspidfI2cMaster, SdkCompletionWatchdogReportsIoError)
{
    Harness h;
    h.accessor.context().config.stall_limit = bus::WaitFor::us(10);
    i2cMaster.wire_error = ESP_ERR_INVALID_STATE;
    i2cMaster.wire_hook = [&] {
        ASSERT_GT(i2cMaster.waits.back(), 0);
        ASSERT_LE(i2cMaster.waits.back(), 100);
        m5::hal::v2::runtime::delayMs(static_cast<uint32_t>(i2cMaster.waits.back()));
    };
    auto result = h.transfer();
    EXPECT_EQ(m5hal_test_support::resultOperation(result), error::error_t::IO_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
}

TEST(EspidfI2cMaster, FailedResetIsStuckWithSeparateEndingError)
{
    Harness h;
    i2cMaster.wire_error  = ESP_ERR_TIMEOUT;
    i2cMaster.reset_error = ESP_ERR_INVALID_STATE;
    auto result           = h.transfer();
    EXPECT_EQ(m5hal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(h.accessor.context().runtime.ending_error, error::error_t::INVALID_STATE);
    EXPECT_EQ(h.accessor.context().runtime.stage, bus::TransferStage::Recover);
    auto ended = h.accessor.endAccess();
    EXPECT_FALSE(ended.has_value());
    EXPECT_EQ(m5hal_test_support::resultError(ended), error::error_t::INVALID_STATE);
    const auto wires = i2cMaster.waits.size();
    auto blocked = h.accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(i2cMaster.waits.size(), wires);
    i2cMaster.reset_error = ESP_OK;
    auto recovered = h.accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(recovered.has_value()) << error::toString(recovered.error());
    auto transferred = h.transfer();
    ASSERT_TRUE(transferred.has_value()) << error::toString(transferred.error());
    EXPECT_GT(i2cMaster.waits.size(), wires);
    auto finished = h.accessor.endAccess();
    EXPECT_TRUE(finished.has_value()) << error::toString(finished.error());
}

TEST(EspidfI2cMaster, FailedRebuildIsStuckAndExhaustedRecoveryDoesNotWaitPastInterval)
{
    Harness h;
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    i2cMaster.wire_hook  = [&] {
        h.accessor.context().runtime.started_us -= 1000000;
        i2cMaster.new_bus_error = ESP_ERR_NO_MEM;
    };
    auto result = h.transfer();
    EXPECT_EQ(m5hal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(h.accessor.context().runtime.ending_error, error::error_t::OUT_OF_RESOURCE);
    i2cMaster.wire_hook = {};
    i2cMaster.new_bus_error = ESP_OK;
    m5hal_hostharness::i2cLineLevel = 0;
    const auto wires = i2cMaster.waits.size();
    auto blocked = h.transfer();
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), error::error_t::TIMEOUT_ERROR);
    auto still_blocked = h.transfer();
    ASSERT_FALSE(still_blocked.has_value());
    EXPECT_EQ(still_blocked.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(i2cMaster.waits.size(), wires);
    m5hal_hostharness::i2cLineLevel = 1;
    auto recovered = h.transfer();
    ASSERT_TRUE(recovered.has_value()) << error::toString(recovered.error());
    EXPECT_GT(i2cMaster.waits.size(), wires);
}

TEST(EspidfI2cMaster, ExhaustedRecoveryWithLowLinesIsStuck)
{
    Harness h;
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    i2cMaster.wire_hook  = [&] {
        h.accessor.context().runtime.started_us -= 1000000;
        m5hal_hostharness::i2cLineLevel = 0;
    };
    auto result = h.transfer();
    EXPECT_EQ(m5hal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(h.accessor.context().runtime.ending_error, error::error_t::TIMEOUT_ERROR);
}
#endif
}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}

#if !defined(M5HAL_TEST_ESPIDF_I2C_MASTER_GEN4)
TEST(EspidfI2cMasterWait, DriverRecoveryPreservesAccessorAcquisitionWait)
{
    Harness h;
    auto ended = h.accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    auto config     = h.accessor.getConfig();
    auto configured = h.accessor.setConfig(config.setLockWait(bus::WaitFor::ms(23)));
    ASSERT_TRUE(configured.has_value()) << error::toString(configured.error());
    auto begun = h.accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    auto transferred     = h.transfer();
    EXPECT_EQ(m5hal_test_support::resultOperation(transferred), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
    EXPECT_EQ(h.accessor.getConfig().lock_wait.microseconds(), 23000u);
}
#endif
