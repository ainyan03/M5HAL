// SPDX-License-Identifier: MIT
#ifndef M5_HAL_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SPI_INL
#define M5_HAL_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SPI_INL

#include "spi.hpp"

#if defined(ESP_PLATFORM) && M5HAL_ESPIDF_SPI_HAS_MASTER

#include "../../detail/esp_err_map.hpp"

#include <driver/gpio.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 1, 0)
#include <soc/soc.h>
#endif

#include <cstddef>
#include <cstdint>
#include <new>
#include <utility>

namespace m5::hal::v2::spi {

namespace {
namespace impl_espidf {

// Chunk staging/accounting (DataChunk, prepareChunk, completeChunk, buffer
// index helpers) lives in chunk_pump.hpp — IDF-free so the seam policies it
// encodes are pinned by the native test_espidf_spi_chunk_pump.
using namespace ::m5::hal::v2::spi::espidf_detail;

// On ESP32 with ESP-IDF 5.5, queueing and waiting added 25–31 us per
// transaction versus polling at 1, 20 and 40 MHz. Allow 50 us of wire time
// before using interrupts, so returning during DMA can repay that overhead.
constexpr uint32_t kMinInterruptWireTimeUs = 50;

error::error_t mapEspErr(::esp_err_t err)
{
    return ::m5::variants::frameworks::espidf::detail::mapEspErrCommon(err, error::error_t::IO_ERROR);
}

bool isHalfDuplexMode(spi::spi_data_mode_t mode)
{
    using spi::spi_data_mode_t;
    return mode == spi_data_mode_t::HalfDuplex || mode == spi_data_mode_t::HalfDuplexWithPinDc ||
           mode == spi_data_mode_t::HalfDuplexWithDcBit || mode == spi_data_mode_t::DualOutput ||
           mode == spi_data_mode_t::DualIo || mode == spi_data_mode_t::QuadOutput || mode == spi_data_mode_t::QuadIo ||
           mode == spi_data_mode_t::OctalOutput || mode == spi_data_mode_t::OctalIo;
}

bool isSingleLaneHalfDuplexMode(spi::spi_data_mode_t mode)
{
    using spi::spi_data_mode_t;
    return mode == spi_data_mode_t::HalfDuplex || mode == spi_data_mode_t::HalfDuplexWithPinDc ||
           mode == spi_data_mode_t::HalfDuplexWithDcBit;
}

result_t<void> setPinLevel(types::gpio_number_t pin, bool level)
{
    if (pin < 0) return {};
    const auto mapped = mapEspErr(::gpio_set_level(static_cast<::gpio_num_t>(pin), level ? 1 : 0));
    if (error::isError(mapped)) return m5::stl::make_unexpected(mapped);
    return {};
}

result_t<void> setPinOutput(types::gpio_number_t pin, bool level)
{
    if (pin < 0) return {};
    const auto mapped = mapEspErr(::gpio_set_direction(static_cast<::gpio_num_t>(pin), GPIO_MODE_INPUT_OUTPUT));
    if (error::isError(mapped)) return m5::stl::make_unexpected(mapped);
    return setPinLevel(pin, level);
}

result_t<void> setDC(types::gpio_number_t dc_pin, int8_t level)
{
    if (level < 0) return {};
    return setPinLevel(dc_pin, level != 0);
}

uint8_t metaByte(uint32_t value, uint8_t index, uint8_t bytes)
{
    const uint8_t shift = static_cast<uint8_t>((bytes - 1u - index) * 8u);
    return static_cast<uint8_t>(value >> shift);
}

}  // namespace impl_espidf
}  // namespace

void Bus_espidf::_failTransfer(error::error_t err)
{
    if (_transfer_failed) {
        return;
    }
    _transfer_failed = true;
    _transfer_error  = err;
    // A failed wait can return before the driver relinquishes its descriptors.
    // Later cleanup may reap them, but must not call the caller's Source/Sink.
    _transfer_src = nullptr;
    _transfer_dst = nullptr;
    _tx_remaining = 0;
    _rx_remaining = 0;
}

void Bus_espidf::_clearTransfer()
{
    _transfer_src    = nullptr;
    _transfer_dst    = nullptr;
    _tx_remaining    = 0;
    _rx_remaining    = 0;
    _transfer_failed = false;
    _transfer_error  = error::error_t::OK;
    _transfer_owner  = nullptr;
    _transfer_totals.clear();
}

result_t<void> Bus_espidf::_fillQueue(bool polling)
{
    using namespace impl_espidf;
    detail::TransferProgressScope progress{_advancing_transfer};
    while (_queued_count < kDmaSlotCount && (_tx_remaining != 0 || _rx_remaining != 0)) {
        // Consider a second chunk only if both chunks can use a single
        // buffer each and no Sink borrow is outstanding.
        if (_queued_count != 0 &&
            (_rx_remaining != 0 || !canPrepareNextWhileInFlight(_dma_slots->slots[_queue_head].chunk))) {
            return {};
        }
        const size_t index = (_queue_head + _queued_count) % kDmaSlotCount;
        auto& slot         = _dma_slots->slots[index];
        auto prepared      = prepareChunk(_transfer_src, _tx_remaining, _transfer_dst, _rx_remaining, slot.buffer,
                                          _max_dma_chunk, _sequential);
        if (!prepared.has_value()) {
            return m5::stl::make_unexpected(prepared.error());
        }
        const auto& chunk = *prepared;
        if (chunk.awaiting_tx) {
            return {};
        }
        if (chunk.tx == 0 && chunk.rx == 0) {
            _tx_remaining = 0;
            _rx_remaining = 0;
            return {};
        }
        slot.chunk             = chunk;
        auto& transaction      = slot.transaction;
        transaction            = {};
        transaction.tx_buffer  = chunk.tx > 0 ? slot.buffer : nullptr;
        transaction.rx_buffer  = chunk.rx > 0 ? _dma_slots->slots[rxBufferIndexForChunk(chunk, index)].buffer : nullptr;
        const size_t wire_bits = (chunk.tx > 0 ? chunk.tx : chunk.rx) * 8u;
        // A half-duplex read uses the RX phase alone. A full-duplex read
        // clocks RX during the transaction's length, even without a TX buffer.
        transaction.length   = chunk.tx == 0 && isHalfDuplexMode(_device_data_mode) ? 0 : wire_bits;
        transaction.rxlength = chunk.rx * 8u;
        const auto status    = polling ? ::spi_device_polling_transmit(_device, &transaction)
                                       : ::spi_device_queue_trans(_device, &transaction, 0);
        const auto err       = mapEspErr(status);
        if (error::isError(err)) {
            return m5::stl::make_unexpected(err);
        }
        if (polling) {
            _completeChunk(slot);
            continue;
        }
        _device_used_interrupts = true;
        ++_queued_count;
    }
    return {};
}

result_t<bool> Bus_espidf::_collectChunk(TickType_t wait)
{
    detail::TransferProgressScope progress{_advancing_transfer};
    ::spi_transaction_t* completed = nullptr;
    const auto status              = ::spi_device_get_trans_result(_device, &completed, wait);
    if (completed == nullptr) {
        if (status == ESP_ERR_TIMEOUT && wait == 0) {
            return false;
        }
        if (status != ESP_OK) {
            return m5::stl::make_unexpected(impl_espidf::mapEspErr(status));
        }
        return m5::stl::make_unexpected(error::error_t::IO_ERROR);
    }

    auto& slot = _dma_slots->slots[_queue_head];
    if (completed != &slot.transaction) {
        return m5::stl::make_unexpected(error::error_t::IO_ERROR);
    }
    _queue_head = (_queue_head + 1) % kDmaSlotCount;
    --_queued_count;
    // ESP-IDF can return a descriptor along with a DMA failure. Its slot
    // is free, but the received bytes cannot be committed to the Sink.
    if (status == ESP_OK) {
        _completeChunk(slot);
    } else {
        _failTransfer(impl_espidf::mapEspErr(status));
    }
    return true;
}

void Bus_espidf::_completeChunk(const DmaSlot& slot)
{
    if (!_transfer_failed) {
        auto result = impl_espidf::completeChunk(_transfer_dst, static_cast<const uint8_t*>(slot.transaction.rx_buffer),
                                                 slot.chunk, _transfer_totals);
        if (!result.has_value()) {
            _failTransfer(result.error());
        }
    }
}

result_t<void> Bus_espidf::_advanceTransfer()
{
    while (_queued_count != 0) {
        auto collected = _collectChunk(0);
        if (!collected.has_value()) {
            _failTransfer(collected.error());
            return m5::stl::make_unexpected(collected.error());
        }
        if (!*collected) {
            break;
        }
    }
    auto filled = _fillQueue();
    if (!filled.has_value()) {
        _failTransfer(filled.error());
    }
    return {};
}

result_t<void> Bus_espidf::_finishTransfer()
{
    while (true) {
        auto advanced = _advanceTransfer();
        if (!advanced.has_value()) {
            return advanced;
        }
        if (_queued_count == 0) {
            if (_tx_remaining != 0) {
                _failTransfer(error::error_t::BUFFER_UNDERFLOW);
                return m5::stl::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
            }
            return {};
        }
        auto collected = _collectChunk(portMAX_DELAY);
        if (!collected.has_value()) {
            _failTransfer(collected.error());
            return m5::stl::make_unexpected(collected.error());
        }
    }
}

result_t<void> Bus_espidf::_takeTransferResult()
{
    // Report the transfer error once, even if cleanup still owns descriptors.
    auto drained   = _finishTransfer();
    const auto err = std::exchange(_transfer_error, error::error_t::OK);
    if (error::isError(err)) {
        return m5::stl::make_unexpected(err);
    }
    return drained;
}

void Bus_espidf::DmaSlotsDeleter::operator()(DmaSlots* slots) const
{
    slots->~DmaSlots();
    ::heap_caps_free(slots);
}

Bus_espidf::~Bus_espidf()
{
    (void)teardownBackend();
    if (_queued_count != 0) {
        // The driver still owns descriptors and can access their buffers.
        (void)_dma_slots.release();
    }
}

result_t<void> Bus_espidf::init(const IBusConfig& config)
{
    return initBackend(config, SPI2_HOST);
}

result_t<void> Bus_espidf::initBackend(const IBusConfig& config, ::spi_host_device_t host)
{
    if (!initializationAllowed(false)) {
        return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (config.pin_clk < 0) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // Re-entry tears down the previous backend.
    auto reset = resetForInitialization();
    if (!reset.has_value()) {
        return reset;
    }
    _config = config;
    _host   = host;

    ::spi_bus_config_t bus_config = {};
    bus_config.mosi_io_num        = static_cast<int>(_config.pin_mosi);
    bus_config.miso_io_num        = static_cast<int>(_config.pin_miso);
    bus_config.sclk_io_num        = static_cast<int>(_config.pin_clk);
    bus_config.quadwp_io_num      = static_cast<int>(_config.pin_d2);
    bus_config.quadhd_io_num      = static_cast<int>(_config.pin_d3);
    bus_config.data4_io_num       = static_cast<int>(_config.pin_d4);
    bus_config.data5_io_num       = static_cast<int>(_config.pin_d5);
    bus_config.data6_io_num       = static_cast<int>(_config.pin_d6);
    bus_config.data7_io_num       = static_cast<int>(_config.pin_d7);
    bus_config.max_transfer_sz    = kMaxDmaChunk;

    const auto status = ::spi_bus_initialize(_host, &bus_config, SPI_DMA_CH_AUTO);
    auto mapped       = impl_espidf::mapEspErr(status);
    if (error::isError(mapped)) {
        ::m5::variants::frameworks::espidf::detail::logDriverSetupFailure("spi_bus_initialize", status, mapped);
        (void)resetForInitialization();
        return m5::stl::make_unexpected(mapped);
    }
    _owns_bus = true;

    if (_config.pin_dc >= 0) {
        auto pin = impl_espidf::setPinOutput(_config.pin_dc, true);
        if (!pin.has_value()) {
            (void)resetForInitialization();
            return pin;
        }
    }

    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)resetForInitialization();
        return initialized;
    }
    return {};
}

bus::CloseOutcome Bus_espidf::teardownBackend(void)
{
    auto drained = _finishTransfer();
    if (!drained.has_value()) {
        return bus::CloseOutcome::partialOrUnknown(drained.error());
    }
    _clearTransfer();
    if (_transaction_active) {
        auto released = impl_espidf::setPinLevel(_active_cs_pin, true);
        if (!released.has_value()) return bus::CloseOutcome::partialOrUnknown(released.error());
        _transaction_active = false;
        _active_cs_pin      = -1;
    }

    const auto teardown = detail_espidf_spi::releaseDriver(
        _owns_bus, ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0),
        [this]() {
            auto removed = removeDevice();
            return removed.has_value() ? error::error_t::OK : removed.error();
        },
        [this]() { return impl_espidf::mapEspErr(::spi_bus_free(_host)); });
    if (teardown.bus_released) {
        _owns_bus = false;
    }

    if (error::isError(teardown.error)) {
        return bus::CloseOutcome::partialOrUnknown(teardown.error);
    }
    _dma_slots.reset();
    return bus::CloseOutcome::success();
}

result_t<void> Bus_espidf::resetForInitialization(void)
{
    auto outcome = teardownBackend();
    if (outcome.disposition == bus::CloseDisposition::Success) {
        return {};
    }
    if (outcome.disposition == bus::CloseDisposition::PartialOrUnknown) {
        quarantineLifecycleAfterPartialTeardown();
    }
    return m5::stl::make_unexpected(outcome.error_code);
}

result_t<void> Bus_espidf::removeDevice(void)
{
    if (_device == nullptr) {
        return {};
    }
    if (_device_used_interrupts) {
        // The ISR can continue to access the device after publishing the
        // last result. Synchronize with its background bus work before removal.
        auto acquired = impl_espidf::mapEspErr(::spi_device_acquire_bus(_device, portMAX_DELAY));
        if (error::isError(acquired)) {
            return m5::stl::make_unexpected(acquired);
        }
        ::spi_device_release_bus(_device);
    }
    auto mapped = impl_espidf::mapEspErr(::spi_bus_remove_device(_device));
    if (error::isError(mapped)) {
        return m5::stl::make_unexpected(mapped);
    }
    _device                 = nullptr;
    _device_freq            = 0;
    _polling_max_bytes      = 0;
    _device_mode            = Mode::Mode0;
    _device_order           = BitOrder::MsbFirst;
    _device_data_mode       = spi::spi_data_mode_t::FullDuplex;
    _device_used_interrupts = false;
    return {};
}

result_t<bool> Bus_espidf::ensureDevice(const spi::MasterAccessConfig& cfg)
{
    if (_device != nullptr && _device_freq == cfg.freq && _device_mode == cfg.spi_mode &&
        _device_order == cfg.bit_order && _device_data_mode == cfg.spi_data_mode) {
        return false;
    }

    auto removed = removeDevice();
    if (!removed.has_value()) {
        return m5::stl::make_unexpected(removed.error());
    }

    ::spi_device_interface_config_t dev_config = {};
    dev_config.clock_speed_hz                  = static_cast<int>(cfg.freq);
    dev_config.mode                            = static_cast<uint8_t>(cfg.spi_mode);
    dev_config.spics_io_num                    = -1;
    dev_config.queue_size                      = kDmaSlotCount;
    const bool half_duplex                     = impl_espidf::isHalfDuplexMode(cfg.spi_data_mode);
    // Without this flag ESP-IDF limits the clock to 26.66 MHz.
    dev_config.flags = SPI_DEVICE_NO_DUMMY;
    if (half_duplex) {
        dev_config.flags |= SPI_DEVICE_HALFDUPLEX;
    }
    if (_config.pin_miso < 0 && impl_espidf::isSingleLaneHalfDuplexMode(cfg.spi_data_mode)) {
        // ESP-IDF single-I/O mode routes the MOSI (SPID) signal back as
        // input during the receive phase.
        dev_config.flags |= SPI_DEVICE_3WIRE;
    }
    if (cfg.bit_order == BitOrder::LsbFirst) {
        dev_config.flags |= SPI_DEVICE_BIT_LSBFIRST;
    }

    auto mapped = impl_espidf::mapEspErr(::spi_bus_add_device(_host, &dev_config, &_device));
    if (error::isError(mapped)) {
        _device = nullptr;
        return m5::stl::make_unexpected(mapped);
    }

    uint32_t effective_freq_hz = 0;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    // For a DMA bus the SDK bounds this by SPI_LL_DMA_MAX_BIT_LEN / 8.
    size_t max_bytes  = 0;
    auto limit_status = impl_espidf::mapEspErr(::spi_bus_get_max_transaction_len(_host, &max_bytes));
    if (error::isError(limit_status)) {
        return m5::stl::make_unexpected(limit_status);
    }
    // Keep full RX chunks aligned to a cache line on chips such as ESP32-P4.
    // The driver allocates a temporary buffer for an unaligned RX length.
    constexpr size_t kDmaChunkAlignment = 64;
    const size_t chunk_limit            = impl_espidf::minSize(kMaxDmaChunk, max_bytes);
    _max_dma_chunk                      = chunk_limit - chunk_limit % kDmaChunkAlignment;
    if (_max_dma_chunk == 0) {
        return m5::stl::make_unexpected(error::error_t::IO_ERROR);
    }
    int freq_khz = 0;
    if (::spi_device_get_actual_freq(_device, &freq_khz) == ESP_OK && freq_khz > 0) {
        effective_freq_hz = static_cast<uint32_t>(freq_khz) * 1000u;
    }
#else
    // Older drivers derive the default SCLK from APB with a 50% duty cycle.
    const int freq_hz = ::spi_get_actual_clock(APB_CLK_FREQ, dev_config.clock_speed_hz, 128);
    if (freq_hz > 0) {
        effective_freq_hz = static_cast<uint32_t>(freq_hz);
    }
#endif
    // Convert the strict wire-time threshold to a byte limit once per clock.
    const auto clock_budget = static_cast<uint64_t>(effective_freq_hz) * impl_espidf::kMinInterruptWireTimeUs;
    _polling_max_bytes      = clock_budget == 0 ? 0 : static_cast<size_t>((clock_budget - 1) / 8000000u);
    _device_freq            = cfg.freq;
    _device_mode            = cfg.spi_mode;
    _device_order           = cfg.bit_order;
    _device_data_mode       = cfg.spi_data_mode;
    return true;
}

result_t<void> Bus_espidf::beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    const auto& cfg = context.config;
    auto drained    = _finishTransfer();
    if (!drained.has_value()) return drained;
    if (cfg.freq == 0) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    // Preflight before device setup can clock the settle bit. These buffers
    // live across accesses, so reserve the Temp pool for short-lived consumers.
    if (!_dma_slots) {
        auto* storage = memory::detail::allocateEspidfTemp(sizeof(DmaSlots));
        if (storage == nullptr) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        _dma_slots.reset(new (storage) DmaSlots);
    }

    auto dev = ensureDevice(cfg);
    if (!dev.has_value()) {
        return m5::stl::make_unexpected(dev.error());
    }
    if (dev.value()) {
        ::spi_transaction_t settle = {};
        settle.length              = 1;
        auto mapped                = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &settle));
        if (error::isError(mapped)) {
            return m5::stl::make_unexpected(mapped);
        }
    }

    _transaction_active = true;
    _active_cs_pin      = cfg.pin_cs;
    auto selected       = impl_espidf::setPinOutput(cfg.pin_cs, false);
    const auto dc_pin   = cfg.pin_dc >= 0 ? cfg.pin_dc : _config.pin_dc;
    if (selected.has_value()) selected = impl_espidf::setDC(dc_pin, 1);
    if (!selected.has_value()) {
        auto released = impl_espidf::setPinLevel(cfg.pin_cs, true);
        if (!released.has_value()) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = released.error();
        } else {
            _transaction_active    = false;
            _active_cs_pin         = -1;
            context.runtime.ending = bus::EndState::Released;
        }
        return selected;
    }
    return {};
}

result_t<void> Bus_espidf::recoverAccessBackend(const bus::OperationRuntime&)
{
    if (!_transaction_active) return {};
    auto drained = _finishTransfer();
    if (!drained.has_value()) return drained;
    _clearTransfer();
    // Recover CS only once all driver-owned descriptors have returned.
    auto released = impl_espidf::setPinLevel(_active_cs_pin, true);
    if (!released.has_value()) return released;
    _transaction_active = false;
    _active_cs_pin      = -1;
    return {};
}

result_t<void> Bus_espidf::endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    auto finished = _takeTransferResult();
    if (_queued_count != 0) {
        context.runtime.ending       = bus::EndState::Stuck;
        context.runtime.ending_error = finished.error();
        return {};
    }
    _clearTransfer();
    auto released = impl_espidf::setPinLevel(_active_cs_pin, true);
    if (!released.has_value()) {
        // The GPIO driver reported a failed release: retain the pin for close()
        // recovery and keep the failure on the termination axis.
        context.runtime.ending       = bus::EndState::Stuck;
        context.runtime.ending_error = released.error();
        return finished;
    }
    _transaction_active    = false;
    _active_cs_pin         = -1;
    context.runtime.ending = bus::EndState::Released;
    return finished;
}

result_t<void> Bus_espidf::transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                           const spi::TransferDesc& desc, data::Source* src, size_t tx_len,
                                           data::Sink* dst, size_t rx_len)
{
    if (_advancing_transfer) {
        return m5::stl::make_unexpected(error::error_t::BUSY);
    }
    auto* owner     = &bus::OperationSlot::contextOwner(context);
    const auto& cfg = context.config;
    auto previous   = _takeTransferResult();
    if (_queued_count == 0) {
        _clearTransfer();
    }
    if (!previous.has_value()) {
        return previous;
    }
    if (!_transaction_active || cfg.freq == 0 || _device == nullptr || desc.command_bytes > 4 ||
        desc.address_bytes > 4) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if ((tx_len > 0 || desc.command_bytes > 0 || desc.address_bytes > 0) && _config.pin_mosi < 0) {
        return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (rx_len > 0 && _config.pin_miso < 0 &&
        (!impl_espidf::isSingleLaneHalfDuplexMode(cfg.spi_data_mode) || _config.pin_mosi < 0)) {
        return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    }

    auto dev = ensureDevice(cfg);
    if (!dev.has_value()) {
        return m5::stl::make_unexpected(dev.error());
    }

    const types::gpio_number_t dc_pin = cfg.pin_dc >= 0 ? cfg.pin_dc : _config.pin_dc;
    if (cfg.pin_dc >= 0 && cfg.pin_dc != _last_acc_dc) {
        auto pin_1 = impl_espidf::setPinOutput(cfg.pin_dc, true);
        if (!pin_1.has_value()) return m5::stl::make_unexpected(pin_1.error());
        _last_acc_dc = cfg.pin_dc;
    }

    const bool has_phase_dc = desc.command_dc_level >= 0 || desc.address_dc_level >= 0 || desc.data_dc_level >= 0;
    if (!has_phase_dc && desc.dc_level_valid) {
        auto pin_2 = impl_espidf::setDC(dc_pin, desc.dc_level ? 1 : 0);
        if (!pin_2.has_value()) return m5::stl::make_unexpected(pin_2.error());
    }

    bool meta_sent = false;
    // Once any part of the request reached the wire, report later errors
    // through completion so the caller can distinguish a partial transfer.
    auto fail = [&](error::error_t err) -> result_t<void> {
        if (meta_sent || _queued_count != 0 || _transfer_totals.tx != 0 || _transfer_totals.rx != 0) {
            _failTransfer(err);
            return {};
        }
        _clearTransfer();
        return m5::stl::make_unexpected(err);
    };

    if (desc.command_bytes > 0) {
        auto pin_3 = impl_espidf::setDC(dc_pin, desc.command_dc_level);
        if (!pin_3.has_value()) return fail(pin_3.error());
        ::spi_transaction_t trans = {};
        trans.flags               = SPI_TRANS_USE_TXDATA;
        trans.length              = desc.command_bytes * 8u;
        for (uint8_t i = 0; i < desc.command_bytes; ++i) {
            trans.tx_data[i] = impl_espidf::metaByte(desc.command, i, desc.command_bytes);
        }
        auto mapped = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &trans));
        meta_sent   = !error::isError(mapped);
        auto pin_4  = impl_espidf::setDC(dc_pin, 1);
        if (!pin_4.has_value()) return fail(pin_4.error());
        if (error::isError(mapped)) {
            return fail(mapped);
        }
    }

    if (desc.address_bytes > 0) {
        auto pin_5 = impl_espidf::setDC(dc_pin, desc.address_dc_level);
        if (!pin_5.has_value()) return fail(pin_5.error());
        ::spi_transaction_t trans = {};
        trans.flags               = SPI_TRANS_USE_TXDATA;
        trans.length              = desc.address_bytes * 8u;
        for (uint8_t i = 0; i < desc.address_bytes; ++i) {
            trans.tx_data[i] = impl_espidf::metaByte(desc.address, i, desc.address_bytes);
        }
        auto mapped = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &trans));
        meta_sent   = meta_sent || !error::isError(mapped);
        auto pin_6  = impl_espidf::setDC(dc_pin, 1);
        if (!pin_6.has_value()) return fail(pin_6.error());
        if (error::isError(mapped)) {
            return fail(mapped);
        }
    }

    if (desc.dummy_cycles > 0) {
        ::spi_transaction_t trans = {};
        trans.length              = desc.dummy_cycles;
        auto mapped               = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &trans));
        if (error::isError(mapped)) {
            return fail(mapped);
        }
        meta_sent = true;
    }

    if (tx_len == 0 && rx_len == 0) {
        return {};
    }

    auto pin_7 = impl_espidf::setDC(dc_pin, desc.data_dc_level);

    if (!pin_7.has_value()) return fail(pin_7.error());
    if (has_phase_dc && desc.data_dc_level < 0) {
        auto pin_8 = impl_espidf::setDC(dc_pin, 1);
        if (!pin_8.has_value()) return fail(pin_8.error());
    }

    _transfer_owner = owner;
    _transfer_src   = src;
    _transfer_dst   = dst;
    _tx_remaining   = tx_len;
    _rx_remaining   = rx_len;
    _sequential     = impl_espidf::isSingleLaneHalfDuplexMode(cfg.spi_data_mode);
    // Full duplex shares clocks. Half duplex budgets both phases, without
    // adding arbitrary caller lengths or multiplying them by the bit rate.
    // A remote refill can leave this request open even with no queued DMA.
    const bool deferred = src != nullptr && data::detail::SourceReadiness::awaitsRefill(*src);
    const bool polling  = !deferred && tx_len <= _polling_max_bytes && rx_len <= _polling_max_bytes &&
                         (!impl_espidf::isHalfDuplexMode(cfg.spi_data_mode) || rx_len <= _polling_max_bytes - tx_len);
    auto filled = _fillQueue(polling);
    if (!filled.has_value()) {
        return fail(filled.error());
    }
    return {};
}

result_t<bus::TransferTotals> Bus_espidf::waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    auto* owner = &bus::OperationSlot::contextOwner(context);
    if (_advancing_transfer || (_queued_count != 0 && _transfer_owner != owner)) {
        return m5::stl::make_unexpected(error::error_t::BUSY);
    }
    auto finished     = _takeTransferResult();
    const auto totals = _transfer_totals;
    if (_queued_count == 0) {
        _clearTransfer();
    }
    if (!finished.has_value()) {
        return m5::stl::make_unexpected(finished.error());
    }
    return totals;
}

bool Bus_espidf::transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    auto* owner = &bus::OperationSlot::contextOwner(context);
    if (_transfer_owner != owner) {
        return false;
    }
    // Source and Sink callbacks can query progress on the owning Access.
    // A slot is still in use during staging or commit, even with no SDK queue entries.
    if (_advancing_transfer) {
        return true;
    }
    if (_queued_count == 0 && _tx_remaining == 0 && _rx_remaining == 0) {
        return false;
    }
    // A failed reap may leave a descriptor owned by the driver. Let the
    // waiter report the error and keep the slot for cleanup to recover.
    return _advanceTransfer().has_value() && (_queued_count != 0 || _tx_remaining != 0 || _rx_remaining != 0);
}

result_t<bool> Bus_espidf::deferredTxDrainedBackend(bus::OperationContext<spi::MasterAccessConfig>&)
{
    if (_advancing_transfer) return false;
    // A reap error can leave DMA busy. _advanceTransfer detaches the source
    // on that path. Keep driver-owned descriptors for explicit recovery.
    auto advanced = _advanceTransfer();
    if (!advanced.has_value()) return m5::stl::make_unexpected(advanced.error());
    return _queued_count == 0 && _tx_remaining == 0 && _rx_remaining == 0;
}

}  // namespace m5::hal::v2::spi

#endif

#endif
