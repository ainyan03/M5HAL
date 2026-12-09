// SPDX-License-Identifier: MIT
//
// SpiPanelConfig leaves `gpio` / `allocator` NULL by default: the panel then
// uses the GPIO group and allocator of the resource domain its SPI bus
// belongs to (never the default Hal's when the bus belongs to another one).
// The native software SPI backend drives the stub GPIO port, so the panel's
// command traffic succeeds without a device. Every locally bound domain
// reaches the same stub pins, so which domain a panel uses is told apart by
// its allocator's temp-release count.
#include <M5HAL_v2.hpp>
#include <lhal/v2/hal/display/spi_display.hpp>
#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

#include <array>
#include <memory>
#include <cstdint>

namespace {
namespace v2 = lhal::v2;
using v2::display::PortableSpiDisplay;
using v2::display::SpiPanelConfig;

constexpr v2::types::gpio_number_t kBl  = 9;
constexpr v2::types::gpio_number_t kRst = 10;

v2::spi::BusConfig busPins(void)
{
    v2::spi::BusConfig cfg;
    cfg.pin_clk  = 4;
    cfg.pin_mosi = 5;
    cfg.pin_miso = 6;
    return cfg;
}

SpiPanelConfig panel(void)
{
    SpiPanelConfig cfg;
    cfg.pin_cs  = 7;
    cfg.pin_dc  = 8;
    cfg.pin_bl  = kBl;
    cfg.pin_rst = kRst;
    cfg.width   = 4u;
    cfg.height  = 4u;
    return cfg;
}

bool level(v2::gpio::GPIOGroup& group, v2::types::gpio_number_t num)
{
    auto pin = group.tryGetPin(num);
    return pin.has_value() && pin->read();
}

// A strided (non-tightly packed) write goes through the staging buffer.
lhal_if_v2_status_t stridedWrite(PortableSpiDisplay& disp)
{
    std::array<uint8_t, 4u * 2u * 8u> px{};
    lhal_if::v2::ImageConstView view(px.data(), lhal_if_v2_pixel_format_rgb565_be(), 4u, 4u, 8u * 2u);
    return disp.handle().writeRect(0u, 0u, view);
}

}  // namespace

TEST(SpiPanelResources, UnsetGpioAndAllocatorComeFromTheBusDomain)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());

    const size_t releases_before = domain.memory().tempReleaseCount();
    PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(bus.value(), panel()), LHAL_IF_V2_OK);

    // RST / BL without a GPIO group used to be INVALID_ARGUMENT.
    EXPECT_TRUE(level(domain.gpio(), kBl));

    const size_t default_before = v2::getM5_Hal().Memory.tempReleaseCount();
    ASSERT_EQ(stridedWrite(disp), LHAL_IF_V2_OK);
    EXPECT_GT(domain.memory().tempReleaseCount(), releases_before);
    EXPECT_EQ(v2::getM5_Hal().Memory.tempReleaseCount(), default_before);

    disp.end();
    EXPECT_FALSE(level(domain.gpio(), kBl));
    EXPECT_TRUE(hal.SPI.close(bus.value()).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST(SpiPanelResources, ExplicitAllocatorIsKept)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());

    v2::ResourceDomain other;
    v2::Hal other_hal{other};
    ASSERT_TRUE(other_hal.begin().has_value());

    SpiPanelConfig cfg = panel();
    cfg.allocator      = &other.memory();
    const size_t bus_before   = domain.memory().tempReleaseCount();
    const size_t other_before = other.memory().tempReleaseCount();
    PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(bus.value(), cfg), LHAL_IF_V2_OK);
    ASSERT_EQ(stridedWrite(disp), LHAL_IF_V2_OK);
    EXPECT_GT(other.memory().tempReleaseCount(), other_before);
    EXPECT_EQ(domain.memory().tempReleaseCount(), bus_before);

    disp.end();
    EXPECT_TRUE(hal.SPI.close(bus.value()).has_value());
    EXPECT_TRUE(hal.end().has_value());
    EXPECT_TRUE(other_hal.end().has_value());
}

TEST(SpiPanelResources, ZeroTempCapStagesOnTheStackOnly)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());

    SpiPanelConfig cfg       = panel();
    cfg.temp_alloc_max_bytes = 0u;
    const size_t releases_before = domain.memory().tempReleaseCount();
    PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(bus.value(), cfg), LHAL_IF_V2_OK);
    ASSERT_EQ(stridedWrite(disp), LHAL_IF_V2_OK);
    EXPECT_EQ(domain.memory().tempReleaseCount(), releases_before);

    disp.end();
    EXPECT_TRUE(hal.SPI.close(bus.value()).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST(SpiPanelResources, ExplicitGpioGroupIsKept)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());

    // A group with no device resolves no pin: BL stays low if it is used,
    // and goes high if the bus domain's group replaced it.
    v2::gpio::GPIOGroup empty{nullptr};
    SpiPanelConfig cfg = panel();
    cfg.gpio           = &empty;
    PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(bus.value(), cfg), LHAL_IF_V2_OK);
    EXPECT_FALSE(level(domain.gpio(), kBl));

    disp.end();
    EXPECT_TRUE(hal.SPI.close(bus.value()).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

// A bus without bound resources (as a remote proxy is) must not lend the
// default Hal's: RST / BL without an explicit group stay INVALID_ARGUMENT.
TEST(SpiPanelResources, BusWithoutBoundResourcesLendsNone)
{
    auto& registry  = v2::bus::GlobalBusRegistry::instance();
    const auto key  = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {40, 41, 42});
    const auto made = registry.acquireOrFind(
        v2::getM5_Hal().resourceDomain().ownerDomainId(), v2::types::bus_kind_t::SPI, v2::bus::BusRole::Master, key,
        []() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
            return std::unique_ptr<v2::bus::IBus>(new v2::spi::Bus());
        });
    ASSERT_TRUE(made.has_value());
    const v2::spi::BusHandle bus{made.value()};

    PortableSpiDisplay disp;
    EXPECT_EQ(disp.begin(bus, panel()), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_TRUE(v2::getM5_Hal().SPI.close(bus).has_value());
}

TEST(SpiPanelResources, ClosedBusIsRejected)
{
    auto& hal = v2::getM5_Hal();
    auto bus  = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());
    ASSERT_TRUE(hal.SPI.close(bus.value()).has_value());

    PortableSpiDisplay disp;
    EXPECT_EQ(disp.begin(bus.value(), panel()), LHAL_IF_V2_CLOSED);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
