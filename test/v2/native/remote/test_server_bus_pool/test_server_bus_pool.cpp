#include "support/transfer_result_assert.hpp"
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <M5HAL_v2.hpp>
#include <m5_hal/hal/v2/remote/server_bus_pool.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace {

using namespace m5::hal::v2;

#define EXPECT_OK_RESULT(expr)                                                           \
    do {                                                                                 \
        auto m5hal_result = (expr);                                                      \
        ASSERT_TRUE(m5hal_test_support::resultCompleted(m5hal_result))                   \
            << "err=" << error::toString(m5hal_test_support::resultError(m5hal_result)); \
    } while (false)

void expectError(const result_t<void>& r, error::error_t expected)
{
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), expected) << "err=" << error::toString(r.error());
}

template <size_t N>
data::ConstDataSpan spanOf(const std::array<uint8_t, N>& bytes)
{
    return data::ConstDataSpan{bytes.data(), bytes.size()};
}

template <size_t N>
void putI16LE(std::array<uint8_t, N>& out, size_t offset, int16_t value)
{
    const auto v    = static_cast<uint16_t>(value);
    out[offset]     = static_cast<uint8_t>(v & 0xFFu);
    out[offset + 1] = static_cast<uint8_t>(v >> 8);
}

std::array<uint8_t, 11> i2sConfig(int16_t bclk, int16_t ws, int16_t dout, int16_t din, uint8_t role = 0)
{
    std::array<uint8_t, 11> out{};
    putI16LE(out, 0, bclk);
    putI16LE(out, 2, ws);
    putI16LE(out, 4, dout);
    putI16LE(out, 6, din);
    out[8]  = role;
    out[9]  = 8;
    out[10] = 8;
    return out;
}

std::array<uint8_t, 5> pdmConfig(int16_t clk, int16_t din, uint8_t rxkb = 8)
{
    std::array<uint8_t, 5> out{};
    putI16LE(out, 0, clk);
    putI16LE(out, 2, din);
    out[4] = rxkb;
    return out;
}

std::array<uint8_t, 4> i2cConfig(int16_t scl, int16_t sda)
{
    std::array<uint8_t, 4> out{};
    putI16LE(out, 0, scl);
    putI16LE(out, 2, sda);
    return out;
}

std::array<uint8_t, 5> i2cConfigWithExtraByte(int16_t scl, int16_t sda, uint8_t extra)
{
    std::array<uint8_t, 5> out{};
    const auto base = i2cConfig(scl, sda);
    out[0]          = base[0];
    out[1]          = base[1];
    out[2]          = base[2];
    out[3]          = base[3];
    out[4]          = extra;
    return out;
}

size_t usedI2CSlots(const remote::ServerPhysicalBusPool& phys)
{
    size_t count = 0;
    for (size_t i = 0; i < remote::kServerBusPoolSlots; ++i) {
        if (phys.i2c[i].used) {
            ++count;
        }
    }
    return count;
}

const remote::PhysI2CSlot* firstUsedI2CSlot(const remote::ServerPhysicalBusPool& phys)
{
    for (size_t i = 0; i < remote::kServerBusPoolSlots; ++i) {
        if (phys.i2c[i].used) {
            return &phys.i2c[i];
        }
    }
    return nullptr;
}

const remote::I2CSlot* findI2CBinding(const remote::ServerBusPool& pool, uint8_t bus_id)
{
    for (size_t i = 0; i < remote::kServerBusPoolSlots; ++i) {
        if (pool.i2c[i].used && pool.i2c[i].bus_id == bus_id) {
            return &pool.i2c[i];
        }
    }
    return nullptr;
}

struct ServerCtx {
    explicit ServerCtx(remote::ServerPhysicalBusPool& phys_pool) : server{data::DataSpan{scratch, sizeof(scratch)}}
    {
        pool.server = &server;
        pool.phys   = &phys_pool;
    }

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server;
    remote::ServerBusPool pool;
};

result_t<void> createI2C(ServerCtx& ctx, uint8_t bus_id, data::ConstDataSpan pin_config)
{
    return remote::ServerBusPool::handler(&ctx.pool, true, types::bus_kind_t::I2C, bus_id, pin_config);
}

result_t<void> releaseI2C(ServerCtx& ctx, uint8_t bus_id)
{
    return remote::ServerBusPool::handler(&ctx.pool, false, types::bus_kind_t::I2C, bus_id, {nullptr, 0});
}

result_t<void> createI2S(ServerCtx& ctx, uint8_t bus_id, data::ConstDataSpan pin_config)
{
    return remote::ServerBusPool::handler(&ctx.pool, true, types::bus_kind_t::I2S, bus_id, pin_config);
}

result_t<void> createPDM(ServerCtx& ctx, uint8_t bus_id, data::ConstDataSpan pin_config)
{
    return remote::ServerBusPool::handler(&ctx.pool, true, types::bus_kind_t::PDM, bus_id, pin_config);
}

class ServerBusPoolPhysicalSharing : public ::testing::Test {
protected:
    void SetUp() override
    {
        EXPECT_OK_RESULT(M5_Hal.init());
    }
};

TEST_F(ServerBusPoolPhysicalSharing, SamePinConfigSharesOnePhysicalSlot)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    ServerCtx b{phys};
    const auto cfg = i2cConfig(22, 21);

    EXPECT_OK_RESULT(createI2C(a, 1, spanOf(cfg)));
    EXPECT_OK_RESULT(createI2C(b, 1, spanOf(cfg)));

    EXPECT_EQ(usedI2CSlots(phys), 1u);
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(phys)->refcount, 2u);
    ASSERT_NE(findI2CBinding(a.pool, 1), nullptr);
    ASSERT_NE(findI2CBinding(b.pool, 1), nullptr);

    EXPECT_OK_RESULT(releaseI2C(a, 1));
    EXPECT_OK_RESULT(releaseI2C(b, 1));
}

TEST_F(ServerBusPoolPhysicalSharing, SamePinsDifferentConfigBytesAreRejected)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    ServerCtx b{phys};
    const auto cfg_a = i2cConfig(22, 21);
    const auto cfg_b = i2cConfigWithExtraByte(22, 21, 0xA5);

    EXPECT_OK_RESULT(createI2C(a, 2, spanOf(cfg_a)));
    expectError(createI2C(b, 2, spanOf(cfg_b)), error::error_t::INVALID_STATE);

    EXPECT_EQ(usedI2CSlots(phys), 1u);
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(phys)->refcount, 1u);
    EXPECT_EQ(findI2CBinding(b.pool, 2), nullptr);

    EXPECT_OK_RESULT(releaseI2C(a, 2));
}

TEST_F(ServerBusPoolPhysicalSharing, FailedCloseQuarantinesThePhysicalSlotInsteadOfFreeingIt)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    const auto cfg = i2cConfig(22, 21);
    EXPECT_OK_RESULT(createI2C(a, 1, spanOf(cfg)));
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);

    // Fault injection with no test-only seam: IBus::close() reports BUSY
    // without touching the backend while an Access holds the close barrier,
    // so an accessor of our own standing on the physical bus is enough to
    // make the pool's close fail for real.
    auto* phys_slot = const_cast<remote::PhysI2CSlot*>(firstUsedI2CSlot(phys));
    i2c::MasterAccessConfig hold_cfg{};
    i2c::MasterAccessor holder{phys_slot->bus, hold_cfg};
    EXPECT_OK_RESULT(holder.beginAccess());

    // The release must not claim success: the driver is still up.
    expectError(releaseI2C(a, 1), error::error_t::BUSY);
    EXPECT_TRUE(phys_slot->used) << "a slot whose close failed was handed back to the free list";
    EXPECT_TRUE(phys_slot->quarantined);
    EXPECT_EQ(usedI2CSlots(phys), 1u);

    // Even after the access ends, the slot stays out of service: nothing
    // proved the backend ever tore down, so re-acquiring those pins would
    // hand a second binding to a bus in an unknown state.
    EXPECT_OK_RESULT(holder.endAccess());
    expectError(createI2C(a, 2, spanOf(cfg)), error::error_t::INVALID_STATE);
    EXPECT_EQ(usedI2CSlots(phys), 1u);

    // The quarantine is per slot, not per pool -- other pins still work.
    const auto other = i2cConfig(20, 19);
    EXPECT_OK_RESULT(createI2C(a, 3, spanOf(other)));
    EXPECT_EQ(usedI2CSlots(phys), 2u);
    EXPECT_OK_RESULT(releaseI2C(a, 3));
    EXPECT_EQ(usedI2CSlots(phys), 1u);
}

TEST_F(ServerBusPoolPhysicalSharing, ReleaseKeepsOtherBindingAndFreesWhenLastReferenceDrops)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    ServerCtx b{phys};
    const auto cfg = i2cConfig(22, 21);

    EXPECT_OK_RESULT(createI2C(a, 3, spanOf(cfg)));
    EXPECT_OK_RESULT(createI2C(b, 3, spanOf(cfg)));

    EXPECT_OK_RESULT(releaseI2C(a, 3));
    EXPECT_EQ(usedI2CSlots(phys), 1u);
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(phys)->refcount, 1u);
    ASSERT_NE(findI2CBinding(b.pool, 3), nullptr);
    EXPECT_NE(findI2CBinding(b.pool, 3)->acc, nullptr);

    EXPECT_OK_RESULT(releaseI2C(b, 3));
    EXPECT_EQ(usedI2CSlots(phys), 0u);

    const auto next_cfg = i2cConfig(20, 19);
    EXPECT_OK_RESULT(createI2C(a, 0, spanOf(next_cfg)));
    EXPECT_EQ(usedI2CSlots(phys), 1u);
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(phys)->refcount, 1u);
    EXPECT_OK_RESULT(releaseI2C(a, 0));
}

TEST_F(ServerBusPoolPhysicalSharing, ReleaseAllOnlyDropsThisConnectionReference)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    ServerCtx b{phys};
    const auto cfg = i2cConfig(22, 21);

    EXPECT_OK_RESULT(createI2C(a, 0, spanOf(cfg)));
    EXPECT_OK_RESULT(createI2C(b, 0, spanOf(cfg)));

    EXPECT_OK_RESULT(a.pool.releaseAll());
    EXPECT_EQ(usedI2CSlots(phys), 1u);
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(phys)->refcount, 1u);
    EXPECT_EQ(findI2CBinding(a.pool, 0), nullptr);
    ASSERT_NE(findI2CBinding(b.pool, 0), nullptr);
    EXPECT_NE(findI2CBinding(b.pool, 0)->acc, nullptr);

    EXPECT_OK_RESULT(b.pool.releaseAll());
    EXPECT_EQ(usedI2CSlots(phys), 0u);
}

TEST_F(ServerBusPoolPhysicalSharing, I2SBusCreateRejectsIncompleteStandardWiringBeforeBackendSelection)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx ctx{phys};

    const auto missing_bclk = i2sConfig(-1, 25, 26, -1);
    expectError(createI2S(ctx, 0, spanOf(missing_bclk)), error::error_t::INVALID_ARGUMENT);

    const auto missing_ws_slave = i2sConfig(24, -1, -1, 26, 1);
    expectError(createI2S(ctx, 0, spanOf(missing_ws_slave)), error::error_t::INVALID_ARGUMENT);

    const auto missing_data = i2sConfig(24, 25, -1, -1);
    expectError(createI2S(ctx, 0, spanOf(missing_data)), error::error_t::INVALID_ARGUMENT);

    const auto valid_rx_only = i2sConfig(24, 25, -1, 26);
    expectError(createI2S(ctx, 0, spanOf(valid_rx_only)), error::error_t::UNSUPPORTED);
}

TEST(RemoteI2SBusInit, RejectsIncompleteStandardWiringBeforeSessionState)
{
    i2s::Bus_remote bus;
    i2s::BusConfig cfg;
    cfg.pin_ws   = 25;
    cfg.pin_dout = 26;

    auto r = bus.init(cfg);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::INVALID_ARGUMENT) << "err=" << error::toString(r.error());
}

TEST_F(ServerBusPoolPhysicalSharing, PDMBusCreateValidatesIndependentPayloadBeforeBackendSelection)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx ctx{phys};

    const auto missing_clk = pdmConfig(-1, 26);
    expectError(createPDM(ctx, 0, spanOf(missing_clk)), error::error_t::INVALID_ARGUMENT);

    const auto missing_din = pdmConfig(24, -1);
    expectError(createPDM(ctx, 0, spanOf(missing_din)), error::error_t::INVALID_ARGUMENT);

    const auto valid = pdmConfig(24, 26);
    expectError(createPDM(ctx, 0, spanOf(valid)), error::error_t::UNSUPPORTED);
}

TEST(RemotePDMBusInit, RejectsWiringBeforeSessionAndReportsMissingSessionSeparately)
{
    pdm::Bus_remote bus;
    pdm::BusConfig cfg;
    cfg.pin_din = 26;
    expectError(bus.init(cfg), error::error_t::INVALID_ARGUMENT);

    cfg.pin_clk = 24;
    expectError(bus.init(cfg), error::error_t::INVALID_STATE);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
