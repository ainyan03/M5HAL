// SPDX-License-Identifier: MIT
#ifndef M5_HAL_SPI_SPI_HPP_
#define M5_HAL_SPI_SPI_HPP_

#include "types.hpp"
#include "../bus/wire_codec.hpp"
#include "../bus/bus.hpp"
#include "../bus/bus_view.hpp"
#include "../bus/hal_backend.hpp"
#include "../bus/managed_bus.hpp"
#include "../bus/managed_facade.hpp"
#include "../bus/registry.hpp"
#include "../data.hpp"
#include "../data/memory.hpp"
#include "../types.hpp"

#include <atomic>
#include <memory>
#include <new>
#include <utility>

/*!
  @namespace m5::hal::v2::spi
  @brief SPI bus, master accessor, transfer descriptor, command/address sugars.

  ## Getting a bus (entry point)

  Buses are obtained from a `Hal` facade instance — `M5_Hal` (the local
  device) or a user-constructed remote `Hal` — never by naming a concrete
  backend type yourself. Remote instances are connected via
  `Hal::connect(endpoint)`; see m5_hal.hpp.

  @code
  m5hal::spi::BusConfig cfg = m5hal::spi::BusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19);
  auto bus = m5hal::M5_Hal.SPI.acquire(cfg);  // result_t<shared_ptr<IBus>>
  if (!bus.has_value()) {
      // handle bus.error()
  }
  @endcode

  Acquiring the same wiring twice returns the same instance (identity
  acquire; see spec/design/bus_accessor.md). The concrete backend is
  selected by the build variant through the config type. Direct
  construction (`spi::Bus bus; bus.init(cfg);`) remains the advanced path.
 */
namespace m5::hal::v2::spi {

namespace detail {
struct TransferCompletion;
struct DeferredTx;

class TransferProgressScope {
public:
    explicit TransferProgressScope(bool& advancing) : _advancing{advancing}, _previous{std::exchange(advancing, true)}
    {
    }
    ~TransferProgressScope()
    {
        _advancing = _previous;
    }

private:
    bool& _advancing;
    const bool _previous;
};
}  // namespace detail

/*!
  @brief Bus-level configuration for SPI.

  Covers plain SPI as well as QSPI / OSPI configurations. Every pin
  is a `gpio_number_t` (`int16_t`); the default `-1` is the invalid
  sentinel. Variants resolve a non-negative value during `init()`
  via the checked creation-domain `GPIOGroup::tryGetPin(num)` lookup (the default
  domain is `M5_Hal.Gpio`; the same
  `GPIOGroup` convention as `IBusConfig`).

  QSPI / OSPI use `pin_mosi` / `pin_miso` / `pin_d2..d7` as the data
  lines. They are kept as named fields rather than a union with an
  anonymous array because the aliasing rules around such a union
  multiply edge cases. If indexed access becomes useful, add a helper
  (`gpio_number_t dataPin(uint8_t idx) const`) instead.
 */
struct IBusConfig : public bus::IBusConfig {
    types::gpio_number_t pin_clk = -1;
    types::gpio_number_t pin_dc  = -1;  ///< Bus-wide D/C default; `MasterAccessConfig::pin_dc` overrides it per device.
    types::gpio_number_t pin_mosi = -1;  ///< data0
    types::gpio_number_t pin_miso = -1;  ///< data1
    types::gpio_number_t pin_d2   = -1;  ///< data2
    types::gpio_number_t pin_d3   = -1;  ///< data3
    types::gpio_number_t pin_d4   = -1;  ///< data4
    types::gpio_number_t pin_d5   = -1;  ///< data5
    types::gpio_number_t pin_d6   = -1;  ///< data6
    types::gpio_number_t pin_d7   = -1;  ///< data7

    constexpr IBusConfig(void) : bus::IBusConfig{types::bus_kind_t::SPI}
    {
    }

    /*! @brief Set the clock pin. */
    constexpr IBusConfig& setPinClk(types::gpio_number_t value) &
    {
        pin_clk = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinClk(types::gpio_number_t value) &&
    {
        return std::move(setPinClk(value));
    }

    /*! @brief Set the D/C pin. */
    constexpr IBusConfig& setPinDc(types::gpio_number_t value) &
    {
        pin_dc = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinDc(types::gpio_number_t value) &&
    {
        return std::move(setPinDc(value));
    }

    /*! @brief Set the MOSI pin. */
    constexpr IBusConfig& setPinMosi(types::gpio_number_t value) &
    {
        pin_mosi = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinMosi(types::gpio_number_t value) &&
    {
        return std::move(setPinMosi(value));
    }

    /*! @brief Set the MISO pin. */
    constexpr IBusConfig& setPinMiso(types::gpio_number_t value) &
    {
        pin_miso = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinMiso(types::gpio_number_t value) &&
    {
        return std::move(setPinMiso(value));
    }

    /*! @brief Set the D2 pin. */
    constexpr IBusConfig& setPinD2(types::gpio_number_t value) &
    {
        pin_d2 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD2(types::gpio_number_t value) &&
    {
        return std::move(setPinD2(value));
    }

    /*! @brief Set the D3 pin. */
    constexpr IBusConfig& setPinD3(types::gpio_number_t value) &
    {
        pin_d3 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD3(types::gpio_number_t value) &&
    {
        return std::move(setPinD3(value));
    }

    /*! @brief Set the D4 pin. */
    constexpr IBusConfig& setPinD4(types::gpio_number_t value) &
    {
        pin_d4 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD4(types::gpio_number_t value) &&
    {
        return std::move(setPinD4(value));
    }

    /*! @brief Set the D5 pin. */
    constexpr IBusConfig& setPinD5(types::gpio_number_t value) &
    {
        pin_d5 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD5(types::gpio_number_t value) &&
    {
        return std::move(setPinD5(value));
    }

    /*! @brief Set the D6 pin. */
    constexpr IBusConfig& setPinD6(types::gpio_number_t value) &
    {
        pin_d6 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD6(types::gpio_number_t value) &&
    {
        return std::move(setPinD6(value));
    }

    /*! @brief Set the D7 pin. */
    constexpr IBusConfig& setPinD7(types::gpio_number_t value) &
    {
        pin_d7 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD7(types::gpio_number_t value) &&
    {
        return std::move(setPinD7(value));
    }
};

}  // namespace m5::hal::v2::spi

namespace m5::hal::v2::bus {

template <>
struct WireCodec<spi::IBusConfig> {
    using Config                  = spi::IBusConfig;
    static constexpr size_t kSize = 6;

    static result_t<size_t> encode(data::DataSpan dst, const Config& cfg)
    {
        if (dst.data == nullptr || dst.size < kSize) {
            return m5::stl::make_unexpected(error::error_t::BUFFER_OVERFLOW);
        }
        wire::putI16(dst.data, cfg.pin_clk);
        wire::putI16(dst.data + 2, cfg.pin_mosi);
        wire::putI16(dst.data + 4, cfg.pin_miso);
        return kSize;
    }

    static result_t<void> decode(data::ConstDataSpan src, Config& cfg)
    {
        if (src.data == nullptr || src.size < kSize) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        cfg.pin_clk  = wire::getI16(src.data);
        cfg.pin_mosi = wire::getI16(src.data + 2);
        cfg.pin_miso = wire::getI16(src.data + 4);
        return {};
    }

private:
    // This tracks both wire fields and fields intentionally kept local.
    struct ConfigLayout : IBusConfig {
        decltype(Config::pin_clk) pin_clk;
        decltype(Config::pin_dc) pin_dc;
        decltype(Config::pin_mosi) pin_mosi;
        decltype(Config::pin_miso) pin_miso;
        decltype(Config::pin_d2) pin_d2;
        decltype(Config::pin_d3) pin_d3;
        decltype(Config::pin_d4) pin_d4;
        decltype(Config::pin_d5) pin_d5;
        decltype(Config::pin_d6) pin_d6;
        decltype(Config::pin_d7) pin_d7;
    };
    static_assert(sizeof(Config) == sizeof(ConfigLayout), "Review the wire codec after changing the config");
};

}  // namespace m5::hal::v2::bus

namespace m5::hal::v2::spi {

/*! @brief Variant-independent portable SPI bus configuration. */
using BusConfig = IBusConfig;

/*!
  @brief Pin + intent acquire request for the logical acquire path.

  Portable acquire uses the build-selected provider. Logical acquire
  gives the wiring (CLK / MOSI / MISO, the
  3-wire core that is the bus identity) plus an `AllocationIntent` (built through
  the kind helpers below, e.g. `spi::requireHardware()`) and lets the factory
  pick hardware vs software at commit time. Identity is still the three core
  pins alone; the intent is not an identity field, so the same wiring with a
  different intent is still one bus.
 */
struct LogicalBusConfig {
    types::gpio_number_t pin_clk  = -1;
    types::gpio_number_t pin_mosi = -1;
    types::gpio_number_t pin_miso = -1;
    types::AllocationIntent intent{};  ///< Capability-based allocation request (HW/SW tier + controller).

    constexpr LogicalBusConfig()
    {
    }

    /*! @brief Set the clock pin. */
    constexpr LogicalBusConfig& setPinClk(types::gpio_number_t value) &
    {
        pin_clk = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinClk(types::gpio_number_t value) &&
    {
        return std::move(setPinClk(value));
    }

    /*! @brief Set the MOSI pin. */
    constexpr LogicalBusConfig& setPinMosi(types::gpio_number_t value) &
    {
        pin_mosi = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinMosi(types::gpio_number_t value) &&
    {
        return std::move(setPinMosi(value));
    }

    /*! @brief Set the MISO pin. */
    constexpr LogicalBusConfig& setPinMiso(types::gpio_number_t value) &
    {
        pin_miso = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinMiso(types::gpio_number_t value) &&
    {
        return std::move(setPinMiso(value));
    }

    /*! @brief Set the bus allocation intent. */
    constexpr LogicalBusConfig& setIntent(types::AllocationIntent value) &
    {
        intent = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setIntent(types::AllocationIntent value) &&
    {
        return std::move(setIntent(value));
    }
};

/*!
  @namespace m5::hal::v2::spi::caps
  @brief SPI backend capability bits. Bits 0-1 are reserved across kinds;
         SPI-local capabilities start at bit 2.
 */
namespace caps {
constexpr types::backend_caps_t HARDWARE = types::backend_caps::HARDWARE;
/*! @brief Backend can receive on MOSI during a MISO-less half-duplex transfer. */
constexpr types::backend_caps_t MOSI_SHARED_RX = 1u << 2;
}  // namespace caps

// --- Allocation-intent helpers (shared builders, defined in bus::) -----------
// Re-export the kind-agnostic intent builders so callers write
// spi::requireHardware() etc.; the capability masks stay internal.
using bus::automatic;
using bus::preferController;
using bus::preferHardware;
using bus::requireController;
using bus::requireHardware;
using bus::software;

/*!
  @brief Require MISO-less half-duplex RX on the MOSI pin.

  Composes with the ordinary allocation helpers. For example,
  `requireMosiSharedRx(preferHardware())` prefers a capable hardware
  controller and falls back to software, while
  `requireMosiSharedRx(requireHardware())` forbids that fallback.

  This requirement must be declared when the bus is acquired. Discovering it
  from an accessor after `commitBuses(m5::hal::v2::bus::WaitForever{})` would be too late to choose a backend
  without replaying a transfer that may already have changed the wire.
 */
constexpr types::AllocationIntent requireMosiSharedRx(types::AllocationIntent intent = {})
{
    intent.require |= caps::MOSI_SHARED_RX;
    return intent;
}

/*!
  @brief Data-path mode of an SPI transfer.
 */
enum class SpiDataMode {
    HalfDuplex,           ///< Half duplex; with no MISO, supported backends receive on MOSI.
    FullDuplex,           ///< Full duplex.
    HalfDuplexWithPinDc,  ///< Half duplex with separate D/C; with no MISO, receive on MOSI.
    FullDuplexWithPinDc,  ///< Full duplex with a separate D/C pin.
    HalfDuplexWithDcBit,  ///< Half duplex with in-band D/C; with no MISO, receive on MOSI.
    FullDuplexWithDcBit,  ///< Full duplex with an in-band D/C bit (9-bit SPI).
    DualOutput,
    DualIo,
    QuadOutput,
    QuadIo,
    OctalOutput,
    OctalIo,
};
typedef SpiDataMode spi_data_mode_t;

/*!
  @brief Accessor-level configuration for an SPI master target.
 */
struct MasterAccessConfig : public bus::IWaitAccessConfig {
    types::gpio_number_t pin_cs = -1;
    /*!
      @brief Per-device D/C pin override.

      `-1` (the default) falls back to the bus-level `pin_dc` — the
      common single-display wiring. Set a non-negative pin to give this
      device its own D/C line, so two display-class devices with
      different D/C wiring can share one bus.
     */
    types::gpio_number_t pin_dc   = -1;
    uint32_t freq                 = 1000000;                      ///< Bus clock frequency in Hz. Default 1 MHz.
    spi_data_mode_t spi_data_mode = spi_data_mode_t::FullDuplex;  ///< Default full duplex.
    // Keep the full enum values so the access boundary can reject invalid casts.
    Mode spi_mode              = Mode::Mode0;         ///< Clock polarity and phase.
    BitOrder bit_order         = BitOrder::MsbFirst;  ///< Bit transmission order.
    uint8_t command_bits       = 0;                   ///< Command-phase length in bits.
    uint8_t address_bits       = 0;                   ///< Address-phase length in bits.
    uint8_t read_dummy_cycles  = 0;                   ///< Dummy cycles inserted before the read data phase.
    uint8_t write_dummy_cycles = 0;                   ///< Dummy cycles inserted before the write data phase.

    constexpr MasterAccessConfig() : bus::IWaitAccessConfig{types::bus_kind_t::SPI}
    {
    }

    /*! @brief Set the bus or channel acquisition wait. */
    constexpr MasterAccessConfig& setLockWait(bus::Wait value) &
    {
        lock_wait = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setLockWait(bus::Wait value) &&
    {
        return std::move(setLockWait(value));
    }

    /*! @brief Set the chip-select pin. */
    constexpr MasterAccessConfig& setPinCs(types::gpio_number_t value) &
    {
        pin_cs = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setPinCs(types::gpio_number_t value) &&
    {
        return std::move(setPinCs(value));
    }

    /*! @brief Set the D/C pin. */
    constexpr MasterAccessConfig& setPinDc(types::gpio_number_t value) &
    {
        pin_dc = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setPinDc(types::gpio_number_t value) &&
    {
        return std::move(setPinDc(value));
    }

    /*! @brief Set the bus clock frequency in Hz. */
    constexpr MasterAccessConfig& setFreq(uint32_t value) &
    {
        freq = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setFreq(uint32_t value) &&
    {
        return std::move(setFreq(value));
    }

    /*! @brief Set the SPI data path mode. */
    constexpr MasterAccessConfig& setSpiDataMode(spi_data_mode_t value) &
    {
        spi_data_mode = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setSpiDataMode(spi_data_mode_t value) &&
    {
        return std::move(setSpiDataMode(value));
    }

    /*! @brief Set the SPI clock polarity and phase mode. */
    constexpr MasterAccessConfig& setSpiMode(Mode value) &
    {
        spi_mode = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setSpiMode(Mode value) &&
    {
        return std::move(setSpiMode(value));
    }

    /*! @brief Set the SPI bit transmission order. */
    constexpr MasterAccessConfig& setBitOrder(BitOrder value) &
    {
        bit_order = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setBitOrder(BitOrder value) &&
    {
        return std::move(setBitOrder(value));
    }

    /*! @brief Set the command phase width in bits. */
    constexpr MasterAccessConfig& setCommandBits(uint8_t value) &
    {
        command_bits = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setCommandBits(uint8_t value) &&
    {
        return std::move(setCommandBits(value));
    }

    /*! @brief Set the address phase width in bits. */
    constexpr MasterAccessConfig& setAddressBits(uint8_t value) &
    {
        address_bits = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setAddressBits(uint8_t value) &&
    {
        return std::move(setAddressBits(value));
    }

    /*! @brief Set the number of dummy cycles before read data. */
    constexpr MasterAccessConfig& setReadDummyCycles(uint8_t value) &
    {
        read_dummy_cycles = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setReadDummyCycles(uint8_t value) &&
    {
        return std::move(setReadDummyCycles(value));
    }

    /*! @brief Set the number of dummy cycles before write data. */
    constexpr MasterAccessConfig& setWriteDummyCycles(uint8_t value) &
    {
        write_dummy_cycles = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setWriteDummyCycles(uint8_t value) &&
    {
        return std::move(setWriteDummyCycles(value));
    }

    /*!
      @name Display-style setup presets.
      @code
      auto cfg = spi::AccessConfig{}
          .setupWithPinDc(PIN_DC)
          .setPinCs(PIN_CS)
          .setFreq(40000000);
      @endcode
      @{
     */
    /*! @brief D/C on a dedicated pin (datasheet: 4-wire / 4-line serial).
               Sets the per-device D/C pin, the matching data-path mode,
               and the 8-bit command phase `writeCommand` expects. */
    constexpr MasterAccessConfig& setupWithPinDc(types::gpio_number_t pin_dc_) &
    {
        pin_dc        = pin_dc_;
        spi_data_mode = spi_data_mode_t::HalfDuplexWithPinDc;
        command_bits  = 8;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setupWithPinDc(types::gpio_number_t pin_dc_) &&
    {
        return std::move(setupWithPinDc(pin_dc_));
    }
    /*! @brief D/C as the 9th in-band bit (datasheet: 3-wire / 3-line
               serial). No D/C pin; the data-path mode carries the bit. */
    constexpr MasterAccessConfig& setupWithDcBit(void) &
    {
        pin_dc        = -1;
        spi_data_mode = spi_data_mode_t::HalfDuplexWithDcBit;
        command_bits  = 8;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setupWithDcBit(void) &&
    {
        return std::move(setupWithDcBit());
    }
    /*! @} */
};

}  // namespace m5::hal::v2::spi

namespace m5::hal::v2::bus {

template <>
struct WireCodec<spi::MasterAccessConfig> {
    using Config                  = spi::MasterAccessConfig;
    static constexpr size_t kSize = 14;

    // The destination must have room for kSize bytes.
    static void encode(uint8_t* dst, const Config& cfg)
    {
        wire::putU16(dst + 0, static_cast<uint16_t>(cfg.pin_cs));
        wire::putU16(dst + 2, static_cast<uint16_t>(cfg.pin_dc));
        wire::putU32(dst + 4, cfg.freq);
        dst[8]  = static_cast<uint8_t>(cfg.spi_data_mode);
        dst[9]  = static_cast<uint8_t>(static_cast<uint8_t>(cfg.spi_mode) |
                                       (cfg.bit_order == spi::BitOrder::LsbFirst ? 0x04 : 0x00));
        dst[10] = cfg.command_bits;
        dst[11] = cfg.address_bits;
        dst[12] = cfg.read_dummy_cycles;
        dst[13] = cfg.write_dummy_cycles;
    }

    static result_t<void> decode(data::ConstDataSpan src, Config& cfg)
    {
        if (src.data == nullptr || src.size < kSize) {
            return m5::stl::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        decodePrefix(src, cfg);
        return {};
    }

    // BusConfigure historically applies only the fields present in a short payload.
    static void decodePrefix(data::ConstDataSpan src, Config& cfg)
    {
        wire::FieldReader r{src};
        uint8_t data_mode = 0;
        uint8_t mode_bits = 0;
        // pin_cs/pin_dc default to the registered (server-side) values: the remote
        // SPI proxy sends -1 because it does not know the device's physical wiring
        // (spec/design/remote.md §SPI — CS is realized server-side). A host that
        // sets them explicitly (>= 0) still overrides.
        int16_t pin_cs = cfg.pin_cs;
        int16_t pin_dc = cfg.pin_dc;
        if (!r.i16(pin_cs) || !r.i16(pin_dc) || !r.u32(cfg.freq) || !r.u8(data_mode) || !r.u8(mode_bits)) {
            return;
        }
        if (pin_cs >= 0) {
            cfg.pin_cs = static_cast<types::gpio_number_t>(pin_cs);
        }
        if (pin_dc >= 0) {
            cfg.pin_dc = static_cast<types::gpio_number_t>(pin_dc);
        }
        cfg.spi_data_mode = static_cast<spi::spi_data_mode_t>(data_mode);
        cfg.spi_mode      = static_cast<spi::Mode>(mode_bits & 0x03);
        cfg.bit_order     = (mode_bits & 0x04) ? spi::BitOrder::LsbFirst : spi::BitOrder::MsbFirst;
        if (!r.u8(cfg.command_bits) || !r.u8(cfg.address_bits)) {
            return;
        }
        if (!r.u8(cfg.read_dummy_cycles)) {
            return;
        }
        (void)r.u8(cfg.write_dummy_cycles);
    }

private:
    // Revisit this codec if the config grows. This mirrors the current ABI
    // with the target's member types and alignment, including local base state.
    struct ConfigLayout : IWaitAccessConfig {
        decltype(Config::pin_cs) pin_cs;
        decltype(Config::pin_dc) pin_dc;
        decltype(Config::freq) freq;
        decltype(Config::spi_data_mode) spi_data_mode;
        decltype(Config::spi_mode) spi_mode;
        decltype(Config::bit_order) bit_order;
        decltype(Config::command_bits) command_bits;
        decltype(Config::address_bits) address_bits;
        decltype(Config::read_dummy_cycles) read_dummy_cycles;
        decltype(Config::write_dummy_cycles) write_dummy_cycles;
    };
    static_assert(sizeof(Config) == sizeof(ConfigLayout), "Review the wire codec after changing the config");
};

}  // namespace m5::hal::v2::bus

namespace m5::hal::v2::spi {

/*!
  @brief Primary short name for the master access config.

  Master is the overwhelmingly common role, so it owns the short name;
  spell out `MasterAccessConfig` only where the contrast with a slave
  configuration matters.
 */
using AccessConfig = MasterAccessConfig;

/*!
  @brief Per-call SPI transfer descriptor.

  Inherits the empty `bus::ITransferDesc` marker and adds SPI-specific
  per-call directives: D/C pin levels, command / address phases, and
  dummy clock counts. Concrete variants decide which directives they
  can honor, but software SPI already consumes this full vocabulary.

  Portability of `dummy_cycles`: it counts clocks (bits), not bytes.
  Bit-granular paths honor any value: software bit-bang, ESP-IDF
  `SPI_TRANS_VARIABLE_DUMMY`, and the Arduino variant on ESP32 (which
  clocks the remainder via `SPIClass::transferBits`). Stock byte-oriented
  Arduino `SPIClass` (non-ESP32) only honors multiples of 8 and rejects
  the remainder with `INVALID_ARGUMENT`. Specify multiples of 8 to stay
  portable across every backend.
 */
struct TransferDesc : public bus::ITransferDesc {
    bool dc_level_valid     = false;
    bool dc_level           = true;
    uint32_t command        = 0;
    uint32_t address        = 0;
    uint8_t command_bytes   = 0;
    uint8_t address_bytes   = 0;
    uint8_t dummy_cycles    = 0;  ///< Dummy clocks (bits) before data; see portability note above.
    int8_t command_dc_level = -1;
    int8_t address_dc_level = -1;
    int8_t data_dc_level    = -1;
};

struct IBus;

/*!
  @brief Master-side accessor for an SPI bus.

  Holds per-target configuration (CS pin, frequency, mode, dummy
  cycles), maps `beginAccess` / `endAccess` to the physical CS scope,
  and exposes the `write` / `read` / `writeCommand*` / `read*` sugars
  that all funnel into a single `transfer` call.
 */
struct MasterAccessor : public bus::IAccessor {
    MasterAccessor(IBus& bus, const MasterAccessConfig& access_config);

    /*!
      @brief Co-owning construction from an acquired shared bus.

      `M5_Hal.SPI.acquire(cfg)` returns a `shared_ptr<IBus>`; constructing
      the accessor from it shares ownership so the bus outlives the
      accessor. Kind-typed (`spi::IBus`) so a non-SPI bus is a compile
      error.
     */
    MasterAccessor(std::shared_ptr<IBus> bus, const MasterAccessConfig& access_config);

    /*!
      @name Unbound construction + typed bind.

      Same contract as the I2C accessor: the unbound gate sits on the
      Access opener (`beginAccess`).
      @{
     */
    MasterAccessor(void)
        : _context{makeOperationContext(bus::detail::AccessConfigFactory::unconfigured<MasterAccessConfig>())}
    {
    }
    explicit MasterAccessor(const MasterAccessConfig& access_config) : _context{makeOperationContext(access_config)}
    {
    }
    /*! @brief Bind (or rebind) to an SPI bus; rejected while a window is open. */
    [[nodiscard]] m5::hal::v2::result_t<void> bind(IBus& bus);
    /*! @} */

    const MasterAccessConfig& getConfig(void) const override
    {
        return _context.config;
    }
    /*! @brief Return the underlying bus as `IBus&` (kind fixed at ctor). */
    IBus& getBus(void) const;

    /*!
      @brief Replace the per-target configuration.

      Fails with `INVALID_STATE` while an Access
      window is open — swapping the config mid-transfer would leave
      the active Access undefined (same contract as the I2C
      accessor).
     */
    [[nodiscard]] m5::hal::v2::result_t<void> setConfig(const MasterAccessConfig& cfg);

    /*!
      @brief Transfer one I/O within an open Access.
      @see The Source/Sink overload for completion and buffer lifetime.
     */
    [[nodiscard]] m5::hal::v2::result_t<bus::TransferTotals> transfer(const TransferDesc& desc,
                                                                      data::ConstDataSpan src_bytes,
                                                                      data::DataSpan dst_bytes);
    /*!
      @brief Source/Sink overload for streaming callers.
      @param tx_len  Caller TX bytes requested from `src`.
      @param rx_len  Caller RX bytes requested into `dst`.

      Call within an active Access. An asynchronous TX-only transfer returns
      its accepted length before completion. Keep the TX buffer alive and
      unchanged, and keep the Source and any backing storage alive through
      `endAccess()`. Transfers with RX wait and return the actual totals.
      A synchronous backend returns completed totals immediately. A helper
      that opens a temporary Access waits for completion before returning.

      Call `transfer`, `transferBusy()` and `endAccess()` from task context
      with interrupts enabled.

      From a Source or Sink callback on this accessor, `transfer`, the
      convenience methods and `endAccess()` return `BUSY`. A convenience
      method that rejects its own arguments returns that error first.
      `transferBusy()` returns true.
     */
    [[nodiscard]] m5::hal::v2::result_t<bus::TransferTotals> transfer(const TransferDesc& desc, data::Source* src,
                                                                      size_t tx_len, data::Sink* dst, size_t rx_len);
    [[nodiscard]] m5::hal::v2::result_t<bus::TransferTotals> transfer(const TransferDesc& desc, data::Source* src,
                                                                      data::Sink* dst, size_t len)
    {
        return transfer(desc, src, src != nullptr ? len : 0, dst, dst != nullptr ? len : 0);
    }
    /*!
      @name Access lifecycle (bus ownership + configuration + CS scope).
      @{
     */
    [[nodiscard]] m5::hal::v2::result_t<void> beginAccess();
    [[nodiscard]] result_t<void> beginAccess(bus::Wait wait);
    [[nodiscard]] result_t<void> endAccess();

private:
    friend struct bus::detail::AccessEnd;
    friend struct detail::TransferCompletion;
    friend struct detail::DeferredTx;
    result_t<void> beginAccessInternal(bus::Wait wait, bool deferred_tx);
    bus::EndResult endAccessInternal();
    result_t<bus::TransferTotals> finishTransfer();
    result_t<void> finishPendingTransfer();
    bool _completion_error_pending = false;
    bool _advancing_transfer       = false;

public:
    /*! @brief Advance outstanding TX and update its status when complete.
        Source/Sink callbacks can run and may block. Check the transfer status
        after this returns false. A completion error observed here is returned
        once by the next transfer or `endAccess()`, whichever is called first. */
    bool transferBusy(void);
    m5::hal::v2::result_t<bus::TransferStatus> getLastTransferStatus(void) const;
    /*! @} */

    /*!
      @name Plain write / read sugars (span, Source/Sink, raw pointer).
      A pending write returns the accepted length. Keep TX buffers and Sources
      valid through `endAccess()`. See `transfer()` for completion and lifetime.
      @{
     */
    m5::hal::v2::result_t<size_t> write(data::ConstDataSpan src_bytes);
    m5::hal::v2::result_t<size_t> write(data::Source& src, size_t len);
    [[nodiscard]] m5::hal::v2::result_t<size_t> read(data::DataSpan dst_bytes);
    [[nodiscard]] m5::hal::v2::result_t<size_t> read(data::Sink& dst, size_t len);
    m5::hal::v2::result_t<size_t> write(const uint8_t* src, size_t len);
    [[nodiscard]] m5::hal::v2::result_t<size_t> read(uint8_t* dst, size_t len);
    /*! @} */

    /*!
      @name Command / address sugars for display-like SPI peripherals.
      TX follows the accepted-count and buffer lifetime rules of `transfer()`.
      @{
     */
    m5::hal::v2::result_t<size_t> writeCommand(data::ConstDataSpan src_bytes);
    m5::hal::v2::result_t<size_t> writeCommand(uint32_t command);
    m5::hal::v2::result_t<size_t> writeCommandAddress(uint32_t command, uint32_t address);
    m5::hal::v2::result_t<size_t> writeCommandData(data::ConstDataSpan src_bytes);
    m5::hal::v2::result_t<size_t> writeCommandData(uint32_t command, data::ConstDataSpan src_bytes);
    m5::hal::v2::result_t<size_t> writeCommandData(uint32_t command, data::Source& src, size_t len);
    m5::hal::v2::result_t<size_t> writeCommandAddressData(uint32_t command, uint32_t address,
                                                          data::ConstDataSpan src_bytes);
    m5::hal::v2::result_t<size_t> writeCommandAddressData(uint32_t command, uint32_t address, data::Source& src,
                                                          size_t len);
    [[nodiscard]] m5::hal::v2::result_t<size_t> readCommandData(uint32_t command, data::DataSpan dst_bytes);
    [[nodiscard]] m5::hal::v2::result_t<size_t> readCommandData(uint32_t command, data::Sink& dst, size_t len);
    [[nodiscard]] m5::hal::v2::result_t<size_t> readCommandAddressData(uint32_t command, uint32_t address,
                                                                       data::DataSpan dst_bytes);
    [[nodiscard]] m5::hal::v2::result_t<size_t> readCommandAddressData(uint32_t command, uint32_t address,
                                                                       data::Sink& dst, size_t len);
    /*! @brief Drive `count` dummy clock cycles (`count` <= 255,
               larger values fail with `INVALID_ARGUMENT`). */
    m5::hal::v2::result_t<size_t> sendDummyClock(size_t count);
    /*! @} */

protected:
    m5::hal::v2::result_t<bus::TransferTotals> transferSync(const TransferDesc& desc, data::ConstDataSpan src_bytes,
                                                            data::DataSpan dst_bytes);
    m5::hal::v2::result_t<bus::TransferTotals> transferSync(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                            data::Sink* dst, size_t rx_len);
    m5::hal::v2::result_t<bus::TransferTotals> startTransfer(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                             data::Sink* dst, size_t rx_len);

    bus::OperationContext<MasterAccessConfig> _context;
    bus::TransferStatus _last_transfer_status;
    data::MemorySource _span_src;
    uint32_t _next_transfer_id = 0;
};

namespace detail {
// Inline bytecode holds frame-backed spans until this internal join returns.
struct TransferCompletion {
    static result_t<bus::TransferTotals> transfer(MasterAccessor& accessor, const TransferDesc& desc,
                                                  data::ConstDataSpan src, data::DataSpan dst)
    {
        auto started = accessor.transfer(desc, src, dst);
        if (started.has_value() && accessor._last_transfer_status.completion == bus::CompletionLevel::Accepted) {
            return accessor.finishTransfer();
        }
        return started;
    }
};
}  // namespace detail

//-------------------------------------------------------------------------

/*!
  @brief Concrete SPI bus base.

  Signature is aligned with `IBus` so accessor sugars converge here. Public
  entries validate the Context and concrete variants implement exactly ONE
  of the two protected backend tiers (see spec/design/spi.md §backend 実装
  seam): tier A `transferBackend` (streaming Source/Sink, the natural home
  for async DMA and remote proxies) or the tier-B chunk hooks
  (`beginTransferBackend` / `transferChunkBackend` / `endTransferBackend`,
  for synchronous vendor APIs). The tier-A default drains Source/Sink as
  paired chunks and drives tier B; tier B is the lowest tier and has no
  functional default (`beginTransferBackend` rejects with `UNSUPPORTED`
  before any Source byte is consumed).
 */
struct IBus : public bus::IBus {
    const IBusConfig& getConfig(void) const override
    {
        return _config;
    }

    m5::hal::v2::result_t<void> beginOperation(bus::OperationContext<MasterAccessConfig>& context);
    m5::hal::v2::result_t<void> endOperation(bus::OperationContext<MasterAccessConfig>& context);
    /*!
      @brief Core SPI transfer entry point.

      The bus reports whether the transfer was accepted or started. The Accessor
      collects per-I/O totals through `waitTransfer()`. The totals count data
      bytes only.

      Read-family accessor sugars (`read` / `readCommandData` /
      `readCommandAddressData`) surface this received count. Write-family
      sugars (`write` / `writeCommand*` / `writeCommandAddressData*`)
      return the accepted data count for an asynchronous TX inside an open
      Access. A completed operation returns the actual count. A Source that
      reaches EOF early can complete with a short count, and a stalled Source
      fails with `BUFFER_UNDERFLOW`.

      `src` / `dst` are nullable (`nullptr` = no data for that direction).
      `tx_len` / `rx_len` bound the caller data phases independently.
      A bus that implements neither backend tier reports `UNSUPPORTED`
      (surfaced by the tier-B `beginTransferBackend` default before any
      Source byte is consumed).
     */
    m5::hal::v2::result_t<void> transfer(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                         data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len);
    [[nodiscard]] m5::hal::v2::result_t<bus::TransferTotals> waitTransfer(
        bus::OperationContext<MasterAccessConfig>& context);
    bool transferBusy(bus::OperationContext<MasterAccessConfig>& context);

protected:
    virtual m5::hal::v2::result_t<void> beginOperationBackend(bus::OperationContext<MasterAccessConfig>& context);
    virtual m5::hal::v2::result_t<void> endOperationBackend(bus::OperationContext<MasterAccessConfig>& context);
    virtual bool supportsDeferredTx() const
    {
        return false;
    }
    /*!
      @brief Tier A (streaming) backend hook.

      The default implementation drains `src` / `dst` as PAIRED chunks
      and drives the tier-B protocol below in a deterministic order:
      `beginTransferBackend` -> `transferChunkBackend` x N ->
      `endTransferBackend`. Once `beginTransferBackend` succeeds,
      `endTransferBackend` is called exactly once even when an
      intermediate step fails (the first error wins over the end error),
      and the base records the TX/RX totals that the
      `waitTransferBackend` default returns. Providers that consume
      Source/Sink directly or complete asynchronously (ESP-IDF DMA,
      remote proxy) override this hook — and then own
      `waitTransferBackend` / `transferBusyBackend` for the join.
     */
    virtual m5::hal::v2::result_t<void> transferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                        const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                        data::Sink* dst, size_t rx_len);
    /*!
      @name Tier B (paired chunk protocol) backend hooks.

      For synchronous vendor APIs (byte/FIFO/whole-buffer alike: CS is
      held by the Access, so repeated vendor calls stay one wire
      transfer). `tx_total` / `rx_total` are upper bounds (a Source may
      EOF early; a Sink lend may truncate the read). The meta phases
      encoded by `desc` (command / address / dummy cycles, D/C
      transitions) are driven in `beginTransferBackend`; begin -> end
      runs even when no data chunk follows (`sendDummyClock` and other
      data-less transfers still emit their meta phases). Each
      `transferChunkBackend` call is synchronous-complete: full-duplex
      overlap arrives as equal-length span pairs, the `tx_len != rx_len`
      remainder as single-sided chunks (the other span empty). Chunk
      spans are valid only for the duration of the hook call — a backend
      that needs the bytes later must copy them.

      `beginTransferBackend` has no functional default: it rejects with
      `UNSUPPORTED` before the tier-A default consumes any Source byte,
      so a bus implementing neither tier degrades to the pre-seam
      `UNSUPPORTED` shape. On `endTransferBackend(aborted == true)` the
      backend terminates only the wire activity it opened and must not
      start new emission; CS stays untouched (Access owns it).
      @{
     */
    virtual m5::hal::v2::result_t<void> beginTransferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                             const TransferDesc& desc, size_t tx_total,
                                                             size_t rx_total);
    virtual m5::hal::v2::result_t<void> transferChunkBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                             data::ConstDataSpan tx_chunk, data::DataSpan rx_chunk);
    virtual m5::hal::v2::result_t<void> endTransferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                           bool aborted);
    /*! @} */
    virtual m5::hal::v2::result_t<bus::TransferTotals> waitTransferBackend(
        bus::OperationContext<MasterAccessConfig>& context);
    virtual bool transferBusyBackend(bus::OperationContext<MasterAccessConfig>& context);
    // Nonblocking drain check for deferred TX. A terminal transfer error
    // does not prove that the driver has returned its descriptors. An error
    // here means reaping failed and the backend has detached caller buffers.
    virtual result_t<bool> deferredTxDrainedBackend(bus::OperationContext<MasterAccessConfig>& context);

    static result_t<void> beginOperationOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.beginOperationBackend(context);
    }
    static result_t<void> endOperationOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.endOperationBackend(context);
    }
    static result_t<void> transferOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context,
                                     const TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                     size_t rx_len)
    {
        return backend.transferBackend(context, desc, src, tx_len, dst, rx_len);
    }
    static result_t<bus::TransferTotals> waitTransferOn(IBus& backend,
                                                        bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.waitTransferBackend(context);
    }
    static bool transferBusyOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.transferBusyBackend(context);
    }
    static result_t<bool> deferredTxDrainedOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.deferredTxDrainedBackend(context);
    }

    IBusConfig _config;
    bus::OperationSlot _operation_slot;

private:
    friend struct detail::DeferredTx;
    /*!
      @brief Totals recorded by the tier-A default for the
      `waitTransferBackend` default to return. Lives on the bus
      (transfers are serialized under the access lock, so one instance
      suffices) and is base-internal: overriding backends never see it.
     */
    bus::TransferTotals _seam_totals{};
};

namespace detail {
struct DeferredTx {
    static bool supported(const IBus& bus)
    {
        return bus.supportsDeferredTx();
    }
    static result_t<void> begin(MasterAccessor& accessor, bool deferred_tx, bus::EndResult& ending);
    static result_t<bool> poll(MasterAccessor& accessor);
    static bus::EndResult finishStuck(MasterAccessor& accessor, error::error_t error);
    static bus::EndResult recover(MasterAccessor& accessor);
};
}  // namespace detail

template <class Policy>
struct NativeProvider;

/*!
  @brief Per-kind Traits for the shared facade and local backend adapter.

  Supplies the concrete SPI types, kind tag, capability, backend selector, and
  the 3-pin (CLK/MOSI/MISO) projection that the kind-neutral
  `bus::ManagedBusFacade` and `bus::LocalKindAdapter` consume.
  `Bus` is forward-declared at
  namespace scope so `BusType` names the public `spi::Bus`, not a nested type.
 */
struct Bus;  // the facade, defined just below

struct BusTraits {
    using IBus               = spi::IBus;
    using IBusConfig         = spi::IBusConfig;
    using LogicalBusConfig   = spi::LogicalBusConfig;
    using MasterAccessConfig = spi::MasterAccessConfig;
    using MasterAccessor     = spi::MasterAccessor;
    using TransferDesc       = spi::TransferDesc;
    using BusType            = Bus;

    static constexpr types::bus_kind_t KIND = types::bus_kind_t::SPI;
    // The current poolable hardware factory is ESP-IDF SPI master; every host
    // it exposes supports SPI_DEVICE_3WIRE. A future factory that differs must
    // supply per-controller caps through LocalKindAdapter::Topology.
    static constexpr types::backend_caps_t CAPS_HARDWARE = caps::HARDWARE | caps::MOSI_SHARED_RX;
    /*! @brief SPI uses the managed policy: `BusView::hardwareInUse()` forwards
               to the backend (see spec/design/bus_accessor.md §managed policy). */
    static constexpr bool MANAGED_ALLOCATION = true;

    template <class Policy>
    using NativeProvider = spi::NativeProvider<Policy>;

    static void applyAdopt(IBusConfig& cfg, const LogicalBusConfig& logical)
    {
        cfg.pin_clk  = logical.pin_clk;
        cfg.pin_mosi = logical.pin_mosi;
        cfg.pin_miso = logical.pin_miso;
    }
    static void fillLogical(LogicalBusConfig& out, const IBusConfig& cfg)
    {
        out.pin_clk  = cfg.pin_clk;
        out.pin_mosi = cfg.pin_mosi;
        out.pin_miso = cfg.pin_miso;
    }
    static bus::ResourceKey identityFromConfig(const IBusConfig& cfg)
    {
        return bus::ResourceKey::fromPins(KIND, {cfg.pin_clk, cfg.pin_mosi, cfg.pin_miso});
    }
    static bus::ResourceKey identityFromLogical(const LogicalBusConfig& req)
    {
        return bus::ResourceKey::fromPins(KIND, {req.pin_clk, req.pin_mosi, req.pin_miso});
    }
    static bool configCompatible(const IBusConfig& current, const IBusConfig& requested)
    {
        return current.pin_clk == requested.pin_clk && current.pin_dc == requested.pin_dc &&
               current.pin_mosi == requested.pin_mosi && current.pin_miso == requested.pin_miso &&
               current.pin_d2 == requested.pin_d2 && current.pin_d3 == requested.pin_d3 &&
               current.pin_d4 == requested.pin_d4 && current.pin_d5 == requested.pin_d5 &&
               current.pin_d6 == requested.pin_d6 && current.pin_d7 == requested.pin_d7;
    }
    /*! @brief Pull-registration hook (see `i2c::BusTraits::registerLocal`). */
    static result_t<void> registerLocal(bus::LocalBackend& backend);
};

/*!
  @brief Runtime facade for an SPI bus (the unsuffixed `spi::Bus`).

  Shares all of `bus::ManagedBusFacade<BusTraits>` (lock + accessor binding,
  swappable backend, query mirror, the hot-swap seam). The only
  SPI-specific addition is the physical operation scope: `beginOperation` /
  `endOperation` are forwarded to the live backend, where they apply the
  device configuration and assert/deassert CS.
 */
struct Bus : public bus::ManagedBusFacade<BusTraits> {
    [[nodiscard]] result_t<void> init(const IBusConfig& config);

protected:
    bool supportsDeferredTx() const override
    {
        return _supports_deferred_tx.load(std::memory_order_acquire);
    }

    void cacheKindBackendMetadata(IBus* backend) override
    {
        _supports_deferred_tx.store(backend != nullptr && detail::DeferredTx::supported(*backend),
                                    std::memory_order_release);
    }

    result_t<void> beginOperationBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        return this->forwardBackend([&](IBus& backend) { return beginOperationOn(backend, context); });
    }

    result_t<void> endOperationBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        return this->forwardBackend([&](IBus& backend) { return endOperationOn(backend, context); });
    }

    result_t<void> transferBackend(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                   data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len) override
    {
        return this->forwardBackend(
            [&](IBus& backend) { return transferOn(backend, context, desc, src, tx_len, dst, rx_len); });
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        return this->forwardBackend([&](IBus& backend) { return waitTransferOn(backend, context); });
    }

    bool transferBusyBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        auto* backend = this->backend();
        return backend != nullptr && transferBusyOn(*backend, context);
    }

    result_t<bool> deferredTxDrainedBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        auto* backend = this->backend();
        if (backend == nullptr) return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
        return deferredTxDrainedOn(*backend, context);
    }

private:
    std::atomic<bool> _supports_deferred_tx{false};
};

/*!
  @brief SPI view delegating registry and allocation to the HAL backend.

  Shares the acquire / logical-acquire / commit / close spine with every
  other kind through `bus::BusViewCore<BusTraits>` (see bus/bus_view.hpp);
  portable and logical acquire plus commit delegate through
  `bus::IHalBackend`,
  allowing the same BusView surface to point at local or future remote
  backends.
 */
class BusView : public bus::BusViewCore<BusTraits> {
public:
    using bus::BusViewCore<BusTraits>::BusViewCore;
};

/*!
  @brief Non-owning SPI bus group; retained for test_bus_group and kinds that
         still use the slot-based publish/lookup table.
 */
using BusGroup = bus::BusGroup<IBus>;

}  // namespace m5::hal::v2::spi

#endif
