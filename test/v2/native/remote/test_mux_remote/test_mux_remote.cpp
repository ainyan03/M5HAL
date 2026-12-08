// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
// Native gtest for RemoteSession / RemoteServerAdapter (new frame-based API).

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <M5HAL_v2.hpp>
#include <m5_hal/variants/frameworks/remote/backend.hpp>
#include <m5_hal/variants/frameworks/remote/detail_helpers.hpp>
#include <m5_hal/hal/v2/remote/server_handler.hpp>
#include <m5_hal/hal/v2/remote/server_bus_pool.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <thread>
#include <vector>

namespace {

using namespace m5::hal::v2;
namespace mem = memory;

size_t pumpValue(data::MuxFrameEncoder& enc)
{
    auto r = enc.pump();
    if (!r.has_value()) {
        ADD_FAILURE() << "MuxFrameEncoder::pump failed: " << error::toString(r.error());
        return 0;
    }
    return r.value();
}

size_t pumpValue(data::MuxFrameDecoder& dec, data::Source& src)
{
    auto r = dec.pump(src);
    if (!r.has_value()) {
        ADD_FAILURE() << "MuxFrameDecoder::pump failed: " << error::toString(r.error());
        return 0;
    }
    return r.value();
}

result_t<bus::TransferTotals> transferI2cThroughAccessor(i2c::IBus& bus, const i2c::MasterAccessConfig& config,
                                                         const i2c::TransferDesc& desc, data::Source* src,
                                                         size_t tx_len, data::Sink* dst, size_t rx_len)
{
    i2c::MasterAccessor accessor{bus, config};
    auto begun = accessor.beginAccess();
    if (!begun.has_value()) {
        return m5::stl::make_unexpected(begun.error());
    }
    auto transferred = accessor.transfer(desc, src, tx_len, dst, rx_len);
    (void)accessor.endAccess();
    return transferred;
}

struct SessionPair {
    mem::Allocator& alloc = mem::defaultAllocator();
    uint8_t wire_ab_buf[4096], wire_ba_buf[4096];
    data::RingFIFO wire_ab, wire_ba;
    data::MuxFrameEncoder enc_a{alloc}, enc_b{alloc};
    data::MuxFrameDecoder dec_a{alloc}, dec_b{alloc};

    SessionPair()
    {
        wire_ab.setBuf(wire_ab_buf, sizeof(wire_ab_buf));
        wire_ba.setBuf(wire_ba_buf, sizeof(wire_ba_buf));
    }

    void pump()
    {
        pumpValue(enc_a);
        transfer(enc_a.output(), wire_ab.sink());
        pumpValue(dec_b, wire_ab.source());

        pumpValue(enc_b);
        transfer(enc_b.output(), wire_ba.sink());
        pumpValue(dec_a, wire_ba.source());
    }

    static void transfer(data::Source& src, data::Sink& dst)
    {
        while (!src.eof()) {
            auto p = src.peek(4096);
            if (!p.has_value() || p.value().size == 0) {
                break;
            }
            auto rsv = dst.reserve(p.value().size);
            if (!rsv.has_value() || rsv.value().size == 0) {
                break;
            }
            size_t n = rsv.value().size < p.value().size ? rsv.value().size : p.value().size;
            ::memcpy(rsv.value().data, p.value().data, n);
            (void)dst.commit(n);
            (void)src.advance(n);
        }
    }
};

class PortMaskRecordingPort : public gpio::IPort {
public:
    uint32_t value         = 0;
    size_t read_pin_calls  = 0;
    size_t read_port_calls = 0;

protected:
    void _writePinEncoded(uint32_t pin_mask, bool v) override
    {
        if (v) {
            value |= pin_mask;
        } else {
            value &= ~pin_mask;
        }
    }
    bool _readPinEncoded(uint32_t pin_mask) override
    {
        ++read_pin_calls;
        return (value & pin_mask) != 0;
    }
    m5::hal::v2::result_t<void> _setPinModeEncoded(uint32_t, types::gpio_mode_t) override
    {
        return {};
    }
    uint32_t _readPortAll() override
    {
        ++read_port_calls;
        return value;
    }
    types::gpio_local_pin_t _toLocalPin(uint32_t pin_mask) const override
    {
        for (uint8_t bit = 0; bit < 32; ++bit) {
            if ((pin_mask & (1u << bit)) != 0) {
                return bit;
            }
        }
        return 0;
    }
    uint32_t _fromLocalPin(types::gpio_local_pin_t pin) const override
    {
        return 1u << (pin & 31);
    }
};

struct PortMaskGPIO : public gpio::IGPIO {
    gpio::IPort* portForPin(types::gpio_local_pin_t) const override
    {
        return &port;
    }
    gpio::IPort* getPort(uint8_t) const override
    {
        return &port;
    }
    uint16_t getPinCount() const override
    {
        return 8;
    }
    uint8_t getPortCount() const override
    {
        return 1;
    }
    mutable PortMaskRecordingPort port;
};

struct TwoPortMaskGPIO : public gpio::IGPIO {
    gpio::IPort* portForPin(types::gpio_local_pin_t pin) const override
    {
        return &ports[pin >> 5];
    }
    gpio::IPort* getPort(uint8_t port) const override
    {
        return &ports[port];
    }
    uint16_t getPinCount() const override
    {
        return 40;
    }
    uint8_t getPortCount() const override
    {
        return 2;
    }
    mutable PortMaskRecordingPort ports[2];
};

struct ReorderedPortMaskGPIO : public gpio::IGPIO {
    gpio::IPort* portForPin(types::gpio_local_pin_t pin) const override
    {
        return &ports[pin == 0 ? 1 : 0];
    }
    gpio::IPort* getPort(uint8_t port) const override
    {
        return &ports[port];
    }
    uint16_t getPinCount() const override
    {
        return 2;
    }
    uint8_t getPortCount() const override
    {
        return 2;
    }
    mutable PortMaskRecordingPort ports[2];
};

struct GpioEventCapture {
    struct Event {
        types::gpio_number_t pin = -1;
        bool level               = false;
    };

    std::vector<Event> events;

    static void onEvent(void* ctx, types::gpio_number_t pin, bool level)
    {
        static_cast<GpioEventCapture*>(ctx)->events.push_back(Event{pin, level});
    }
};

result_t<void> pollGpioEventBody(remote::RemoteServerHandler& handler, std::vector<uint8_t>& event_body)
{
    event_body.clear();

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));

    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind != frame::Kind::Event) {
                return;
            }
            auto* body = static_cast<std::vector<uint8_t>*>(ctx);
            body->assign(view.payload.data, view.payload.data + view.payload.size);
        },
        &event_body);

    auto poll = remote::RemoteServerHandler::poll(&handler, enc);
    if (!poll.has_value()) {
        return m5::stl::make_unexpected(poll.error());
    }
    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());
    return {};
}

result_t<void> decodeGpioEventBody(const std::vector<uint8_t>& event_body, GpioEventCapture& capture)
{
    bytecode::BytecodeRunner runner{mem::defaultAllocator()};
    runner.setReceiveOnly(true);
    runner.setGpioEventHandler(&GpioEventCapture::onEvent, &capture);
    auto run = runner.runEvent({event_body.data(), event_body.size()});
    if (!run.has_value()) {
        return m5::stl::make_unexpected(run.error());
    }
    return {};
}

class RemoteTestHal : public Hal {
public:
    explicit RemoteTestHal(bus::IHalBackend* backend) : Hal{backend}
    {
    }
};

class RecordingI2SBus : public i2s::IBus {
public:
    result_t<void> endOperationBackend(bus::OperationContext<i2s::AccessConfig>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }

    explicit RecordingI2SBus(size_t max_write) : max_write_per_call{max_write}
    {
    }

    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{}
            .enable(bus::BusFeature::Transmit)
            .enable(bus::BusFeature::Receive)
            .enable(bus::BusFeature::FullDuplex)
            .setLimit(bus::BusLimit::MaxAtomicTxBytes, 1024)
            .setLimit(bus::BusLimit::MaxAtomicRxBytes, 1024)
            .build();
    }

    result_t<size_t> writeBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Source* src,
                                  size_t len) override
    {
        last_cfg = context.config;
        ++write_calls;
        const size_t limit = len < max_write_per_call ? len : max_write_per_call;
        size_t done        = 0;
        while (done < limit && src != nullptr && !src->eof()) {
            auto p = src->peek(limit - done);
            if (!p.has_value()) {
                return m5::stl::make_unexpected(p.error());
            }
            if (p.value().size == 0) {
                break;
            }
            bytes.insert(bytes.end(), p.value().data, p.value().data + p.value().size);
            auto adv = src->advance(p.value().size);
            if (!adv.has_value()) {
                return m5::stl::make_unexpected(adv.error());
            }
            done += p.value().size;
        }
        return done;
    }

    result_t<size_t> readBackend(bus::OperationContext<i2s::AccessConfig>&, data::Sink* dst, size_t len) override
    {
        ++read_calls;
        const auto count = std::min(len, read_available);
        if (count == 0) return size_t{0};
        auto reserved = dst->reserve(count);
        if (!reserved.has_value()) return m5::stl::make_unexpected(reserved.error());
        std::memset(reserved->data, 0x39, reserved->size);
        auto committed = dst->commit(reserved->size);
        if (!committed.has_value()) return m5::stl::make_unexpected(committed.error());
        return reserved->size;
    }

    size_t read_available = 0;
    size_t read_calls = 0;
    size_t max_write_per_call = 0;
    size_t write_calls        = 0;
    i2s::AccessConfig last_cfg{};
    std::vector<uint8_t> bytes;
};

class EchoUARTBus : public uart::IBus {
public:
    error::error_t tx_end_error = error::error_t::OK;

    result_t<void> endOperationBackend(bus::OperationContext<uart::AccessConfig>& context) override
    {
        if (context.runtime.mode == bus::OperationMode::Tx && error::isError(tx_end_error)) {
            return m5::stl::make_unexpected(tx_end_error);
        }
        context.runtime.ending = bus::EndState::Released;
        return {};
    }

    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{}
            .enable(bus::BusFeature::Transmit)
            .enable(bus::BusFeature::Receive)
            .enable(bus::BusFeature::FullDuplex)
            .build();
    }

    result_t<size_t> writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                  size_t len) override
    {
        const auto& cfg = context.config;
        last_cfg        = cfg;
        if (++write_calls > timeout_after_writes) return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
        const size_t limit = len < max_write_per_call ? len : max_write_per_call;
        size_t done        = 0;
        while (done < limit && src != nullptr && !src->eof()) {
            auto p = src->peek(limit - done);
            if (!p.has_value()) {
                return m5::stl::make_unexpected(p.error());
            }
            if (p.value().size == 0) {
                break;
            }
            rx_queue.insert(rx_queue.end(), p.value().data, p.value().data + p.value().size);
            auto adv = src->advance(p.value().size);
            if (!adv.has_value()) {
                return m5::stl::make_unexpected(adv.error());
            }
            done += p.value().size;
        }
        return done;
    }

    result_t<size_t> readBackend(bus::OperationContext<uart::AccessConfig>& context, data::Sink* dst,
                                 size_t len) override
    {
        const auto& cfg = context.config;
        last_cfg        = cfg;
        ++read_calls;
        read_first_timeouts.push_back(bus::detail::waitMilliseconds(cfg.first_byte_timeout));
        const size_t limit = len < max_read_per_call ? len : max_read_per_call;
        size_t done        = 0;
        while (done < limit && dst != nullptr && !dst->closed() && !rx_queue.empty()) {
            auto rsv = dst->reserve(limit - done);
            if (!rsv.has_value()) {
                return m5::stl::make_unexpected(rsv.error());
            }
            if (rsv.value().size == 0) {
                break;
            }
            size_t n = rsv.value().size < rx_queue.size() ? rsv.value().size : rx_queue.size();
            ::memcpy(rsv.value().data, rx_queue.data(), n);
            rx_queue.erase(rx_queue.begin(), rx_queue.begin() + static_cast<std::vector<uint8_t>::difference_type>(n));
            auto commit = dst->commit(n);
            if (!commit.has_value()) {
                return m5::stl::make_unexpected(commit.error());
            }
            done += n;
        }
        return done;
    }

    result_t<size_t> readableBytesBackend(bus::OperationContext<uart::AccessConfig>& context) override
    {
        last_cfg = context.config;
        return rx_queue.size();
    }

    uart::AccessConfig last_cfg{};
    std::vector<uint8_t> rx_queue;
    size_t max_write_per_call = static_cast<size_t>(-1);
    size_t max_read_per_call  = static_cast<size_t>(-1);
    size_t write_calls        = 0;
    size_t timeout_after_writes = SIZE_MAX;
    size_t read_calls         = 0;
    std::vector<uint32_t> read_first_timeouts;
};

class SplitRxSPIBus : public spi::IBus {
public:
    error::error_t end_error = error::error_t::OK;
    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        context.runtime.ending = end_error == error::error_t::OK ? bus::EndState::Released : bus::EndState::Unknown;
        if (end_error != error::error_t::OK) {
            return m5::stl::make_unexpected(end_error);
        }
        return {};
    }

    explicit SplitRxSPIBus(size_t max_rx) : max_rx_per_call{max_rx}
    {
    }

protected:
    result_t<void> transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                   const spi::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override
    {
        (void)context;
        (void)desc;
        ++transfer_calls;
        bus::TransferTotals totals{};
        size_t consumed = 0;
        while (consumed < tx_len && src != nullptr && !src->eof()) {
            auto p = src->peek(tx_len - consumed);
            if (!p.has_value()) {
                return m5::stl::make_unexpected(p.error());
            }
            if (p.value().size == 0) {
                break;
            }
            tx_bytes.insert(tx_bytes.end(), p.value().data, p.value().data + p.value().size);
            auto adv = src->advance(p.value().size);
            if (!adv.has_value()) {
                return m5::stl::make_unexpected(adv.error());
            }
            consumed += p.value().size;
        }
        totals.tx = consumed;

        const size_t rx_step = rx_len < max_rx_per_call ? rx_len : max_rx_per_call;
        if (rx_step != 0 && dst != nullptr) {
            auto rsv = dst->reserve(rx_step);
            if (!rsv.has_value()) {
                return m5::stl::make_unexpected(rsv.error());
            }
            const size_t n = rsv.value().size < rx_step ? rsv.value().size : rx_step;
            for (size_t i = 0; i < n; ++i) {
                rsv.value().data[i] = static_cast<uint8_t>(0xA0u + ((rx_cursor + i) & 0x0Fu));
            }
            auto commit = dst->commit(n);
            if (!commit.has_value()) {
                return m5::stl::make_unexpected(commit.error());
            }
            rx_cursor += n;
            totals.rx = n;
        }
        last_totals = totals;
        return {};
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        (void)context;
        auto out    = last_totals;
        last_totals = bus::TransferTotals{};
        return out;
    }

public:
    size_t max_rx_per_call = 0;
    size_t transfer_calls  = 0;
    size_t rx_cursor       = 0;
    std::vector<uint8_t> tx_bytes;
    bus::TransferTotals last_totals;
};

class PacedSPIBus : public SplitRxSPIBus {
public:
    PacedSPIBus() : SplitRxSPIBus{0}
    {
    }

    enum class Event { Begin, Start, Drain, End };
    std::vector<Event> events;
    std::vector<spi::TransferDesc> commands;
    size_t stream_calls                     = 0;
    bool supported                          = true;
    bool hold_dma                           = false;
    bool waited_before_dma_returned         = false;
    bool end_stuck                          = false;
    size_t recoveries                       = 0;
    error::error_t start_error              = error::error_t::OK;
    error::error_t begin_error              = error::error_t::OK;
    error::error_t reap_error               = error::error_t::OK;
    bool lose_deferred_on_lock              = false;
    data::MuxFrameDecoder* observed_decoder = nullptr;
    remote::SPISlot* observed_binding       = nullptr;
    uint8_t observed_stream_id              = 0;

    size_t dmaBytes() const
    {
        return _in_flight.size();
    }

protected:
    bool supportsDeferredTx() const override
    {
        return supported;
    }

    result_t<void> acquireAccessLock(bus::IAccessor& accessor, uint32_t timeout_ms) override
    {
        auto locked = spi::IBus::acquireAccessLock(accessor, timeout_ms);
        if (locked.has_value() && lose_deferred_on_lock) supported = false;
        return locked;
    }

    result_t<void> beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        events.push_back(Event::Begin);
        if (error::isError(begin_error)) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = error::error_t::INVALID_ARGUMENT;
            return m5::stl::make_unexpected(begin_error);
        }
        return {};
    }

    result_t<void> transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                   const spi::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override
    {
        events.push_back(Event::Start);
        commands.push_back(desc);
        if (src == nullptr || !data::detail::SourceReadiness::awaitsRefill(*src)) {
            return SplitRxSPIBus::transferBackend(context, desc, src, tx_len, dst, rx_len);
        }
        ++stream_calls;
        ++transfer_calls;
        EXPECT_EQ(rx_len, 0u);
        if (error::isError(start_error)) return m5::stl::make_unexpected(start_error);
        _source    = src;
        _remaining = tx_len;
        return {};
    }

    bool transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>&) override
    {
        if (_source == nullptr) return false;
        if (hold_dma && !_in_flight.empty()) return true;
        drainChunk();
        if (_remaining == 0 || _source->eof()) return false;
        auto peeked = _source->peek(std::min<size_t>(_remaining, 512));
        if (!peeked.has_value()) {
            _error = peeked.error();
            return false;
        }
        if (peeked->size == 0) return !_source->closed();
        _in_flight.assign(peeked->data, peeked->data + peeked->size);
        _remaining -= peeked->size;
        auto advanced = _source->advance(peeked->size);
        if (!advanced.has_value()) {
            _error = advanced.error();
            return false;
        }
        return true;
    }

    result_t<bool> deferredTxDrainedBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        if (error::isError(reap_error)) {
            _source = nullptr;
            return m5::stl::make_unexpected(reap_error);
        }
        return !transferBusyBackend(context);
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        if (_source == nullptr) return SplitRxSPIBus::waitTransferBackend(context);
        if (observed_decoder != nullptr) {
            EXPECT_NE(observed_decoder->source(observed_stream_id), nullptr);
        }
        EXPECT_TRUE(_source->closed());
        EXPECT_TRUE(_source->eof());
        waited_before_dma_returned |= hold_dma && !_in_flight.empty();
        drainChunk();
        _source                = nullptr;
        const auto transferred = std::exchange(_transferred, 0);
        if (error::isError(_error)) return m5::stl::make_unexpected(std::exchange(_error, error::error_t::OK));
        return bus::TransferTotals{transferred, 0};
    }

    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        EXPECT_EQ(_source, nullptr);
        if (observed_binding != nullptr) EXPECT_TRUE(observed_binding->used);
        if (observed_decoder != nullptr) EXPECT_NE(observed_decoder->source(observed_stream_id), nullptr);
        events.push_back(Event::End);
        if (end_stuck) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = error::error_t::INVALID_ARGUMENT;
            return {};
        }
        return SplitRxSPIBus::endOperationBackend(context);
    }

    result_t<void> recoverAccessBackend(const bus::OperationRuntime&) override
    {
        ++recoveries;
        if (error::isError(reap_error)) return m5::stl::make_unexpected(reap_error);
        if (end_stuck) return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        drainChunk();
        return {};
    }

private:
    void drainChunk()
    {
        if (_in_flight.empty()) return;
        events.push_back(Event::Drain);
        tx_bytes.insert(tx_bytes.end(), _in_flight.begin(), _in_flight.end());
        _transferred += _in_flight.size();
        _in_flight.clear();
    }

    data::Source* _source = nullptr;
    size_t _remaining     = 0;
    size_t _transferred   = 0;
    error::error_t _error = error::error_t::OK;
    std::vector<uint8_t> _in_flight;
};

class PatternI2CBus : public i2c::IBus {
public:
    PatternI2CBus(uint16_t ack_address, size_t max_rx, uint32_t advertised_frequency = 400000)
        : advertised_frequency_hz{advertised_frequency}, ack_addr{ack_address}, max_rx_per_call{max_rx}
    {
    }

    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{}
            .enable(bus::BusFeature::MasterTransfer)
            .enable(bus::BusFeature::Transmit)
            .enable(bus::BusFeature::Receive)
            .setLimit(bus::BusLimit::MaxFrequencyHz, advertised_frequency_hz)
            .build();
    }

protected:
    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                   const i2c::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override
    {
        auto result = [&]() -> result_t<void> {
            const auto& cfg = context.config;
            ++transfer_calls;
            ready_totals.clear();
            last_addr = cfg.address;

            if (cfg.address != ack_addr) {
                return m5::stl::make_unexpected(error::error_t::I2C_NO_ACK);
            }
            if (desc.prefix_len == 0 && tx_len == 0 && rx_len == 0) {
                ++probe_calls;
                return {};
            }

            size_t consumed = 0;
            while (consumed < tx_len && src != nullptr && !src->eof()) {
                auto p = src->peek(tx_len - consumed);
                if (!p.has_value()) {
                    return m5::stl::make_unexpected(p.error());
                }
                if (p.value().size == 0) {
                    break;
                }
                tx_bytes.insert(tx_bytes.end(), p.value().data, p.value().data + p.value().size);
                auto adv = src->advance(p.value().size);
                if (!adv.has_value()) {
                    return m5::stl::make_unexpected(adv.error());
                }
                consumed += p.value().size;
            }

            size_t produced      = 0;
            const size_t rx_step = rx_len < max_rx_per_call ? rx_len : max_rx_per_call;
            while (produced < rx_step && dst != nullptr && !dst->closed()) {
                auto rsv = dst->reserve(rx_step - produced);
                if (!rsv.has_value()) {
                    return m5::stl::make_unexpected(rsv.error());
                }
                if (rsv.value().size == 0) {
                    break;
                }
                size_t n = rsv.value().size;
                if (n > rx_step - produced) {
                    n = rx_step - produced;
                }
                for (size_t i = 0; i < n; ++i) {
                    rsv.value().data[i] = static_cast<uint8_t>((rx_cursor + i) & 0xFFu);
                }
                auto commit = dst->commit(n);
                if (!commit.has_value()) {
                    return m5::stl::make_unexpected(commit.error());
                }
                produced += n;
            }
            rx_cursor += produced;
            ready_totals = bus::TransferTotals{consumed, produced};
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::m5::hal::v2::bus::EndState::Released : ::m5::hal::v2::bus::EndState::Unknown;
        return result;
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override
    {
        auto result = [&]() -> result_t<bus::TransferTotals> {
            auto out = ready_totals;
            ready_totals.clear();
            return out;
        }();
        context.runtime.ending =
            result.has_value() ? ::m5::hal::v2::bus::EndState::Released : ::m5::hal::v2::bus::EndState::Unknown;
        return result;
    }

public:
    uint32_t advertised_frequency_hz = 400000;
    uint16_t ack_addr                = 0x42;
    size_t max_rx_per_call           = 0;
    size_t transfer_calls            = 0;
    size_t probe_calls               = 0;
    size_t rx_cursor                 = 0;
    uint16_t last_addr               = 0;
    std::vector<uint8_t> tx_bytes;
    bus::TransferTotals ready_totals;
};

class FragmentedMemorySource : public data::Source {
public:
    FragmentedMemorySource(data::ConstDataSpan bytes, size_t fragment) : _bytes{bytes}, _fragment{fragment}
    {
    }

    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t remaining = _cursor < _bytes.size ? _bytes.size - _cursor : 0;
        const size_t n         = std::min(std::min(max_len, _fragment), remaining);
        return data::ConstDataSpan{_cursor == 0 ? _bytes.data : _bytes.data + _cursor, n};
    }
    result_t<void> advance(size_t n) override
    {
        _cursor += std::min(n, _bytes.size - _cursor);
        return {};
    }
    bool eof() const override
    {
        return _cursor >= _bytes.size;
    }

private:
    data::ConstDataSpan _bytes;
    size_t _fragment = 1;
    size_t _cursor   = 0;
};

class EmptyStateSource : public data::Source {
public:
    explicit EmptyStateSource(bool closed) : _closed{closed}
    {
    }

    result_t<data::ConstDataSpan> peek(size_t) override
    {
        return data::ConstDataSpan{};
    }
    result_t<void> advance(size_t) override
    {
        return {};
    }
    bool eof() const override
    {
        return _closed;
    }
    bool closed() const override
    {
        return _closed;
    }

private:
    bool _closed;
};

struct CapturedMuxFrame {
    frame::Kind kind = frame::Kind::Padding;
    uint8_t seq      = 0;
    std::vector<uint8_t> payload;
};

struct MuxFrameCapture {
    std::vector<CapturedMuxFrame> frames;

    static void onFrame(void* ctx, const frame::View& view)
    {
        auto* cap = static_cast<MuxFrameCapture*>(ctx);
        CapturedMuxFrame out;
        out.kind = view.kind;
        out.seq  = view.b3;
        if (view.payload.size != 0) {
            out.payload.assign(view.payload.data, view.payload.data + view.payload.size);
        }
        cap->frames.push_back(out);
    }
};

static void pumpEncoderToDecoder(data::MuxFrameEncoder& enc, data::RingFIFO& wire, data::MuxFrameDecoder& dec)
{
    pumpValue(enc);
    SessionPair::transfer(enc.output(), wire.sink());
    pumpValue(dec, wire.source());
}

// Registry/lifetime scenarios use the real protocol endpoint. These plain HAL
// buses intentionally advertise no optional instance capabilities.
class DynamicBusCreatePeer {
public:
    explicit DynamicBusCreatePeer(SessionPair& pair)
        : _server{{_scratch, sizeof(_scratch)}},
          _adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()}
    {
        _handler.server = &_server;
        _server.setBusCreateHandler(&DynamicBusCreatePeer::onBusCreate, this);
        _adapter.setHandler(&remote::RemoteServerHandler::handler, &_handler);
        _adapter.setPollHandler(&remote::RemoteServerHandler::poll, &_handler);
    }
    size_t create_count  = 0;
    size_t release_count = 0;
    bool fail_release    = false;
    std::function<void()> release_hook;
    types::bus_kind_t last_kind{types::bus_kind_t::I2C};
    uint8_t last_bus_id = 0xff;
    std::vector<uint8_t> last_pin_config;

private:
    static result_t<void> onBusCreate(void* ctx, bool create, types::bus_kind_t kind, uint8_t id,
                                      data::ConstDataSpan pins)
    {
        auto& p       = *static_cast<DynamicBusCreatePeer*>(ctx);
        p.last_kind   = kind;
        p.last_bus_id = id;
        if (!create && p.fail_release) return m5::stl::make_unexpected(error::error_t::IO_ERROR);
        if (create) {
            ++p.create_count;
            p.last_pin_config.assign(pins.data, pins.data + pins.size);
            switch (kind) {
                case types::bus_kind_t::I2C:
                    return p._server.runner().registerI2C(id, p._i2c_acc);
                case types::bus_kind_t::SPI:
                    return p._server.runner().registerSPI(id, p._spi_acc);
                case types::bus_kind_t::UART:
                    return p._server.runner().registerUART(id, p._uart_acc);
                case types::bus_kind_t::I2S:
                    return p._server.runner().registerI2S(id, p._i2s_acc);
                default:
                    return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
            }
        }
        if (p.release_hook) p.release_hook();
        ++p.release_count;
        p.last_pin_config.clear();
        switch (kind) {
            case types::bus_kind_t::I2C:
                p._server.runner().unregisterI2C(id);
                break;
            case types::bus_kind_t::SPI:
                p._server.runner().unregisterSPI(id);
                break;
            case types::bus_kind_t::UART:
                p._server.runner().unregisterUART(id);
                break;
            case types::bus_kind_t::I2S:
                p._server.runner().unregisterI2S(id);
                break;
            default:
                break;
        }
        return {};
    }
    uint8_t _scratch[remote::kMaxScriptSize];
    remote::Server _server;
    remote::RemoteServerHandler _handler;
    i2c::IBus _i2c_bus;
    spi::IBus _spi_bus;
    uart::IBus _uart_bus;
    i2s::IBus _i2s_bus;
    i2c::MasterAccessor _i2c_acc{_i2c_bus, i2c::MasterAccessConfig{}};
    spi::MasterAccessor _spi_acc{_spi_bus, spi::MasterAccessConfig{}};
    uart::Accessor _uart_acc{_uart_bus, uart::AccessConfig{}};
    i2s::Accessor _i2s_acc{_i2s_bus, i2s::AccessConfig{}};
    remote::RemoteServerAdapter _adapter;
};

class CapabilityBusCreatePeer {
public:
    CapabilityBusCreatePeer(SessionPair& pair, uint32_t frequency = 400000,
                            uint32_t rx_ceiling = remote::kMaxTransferRx)
        : _server{{_scratch, sizeof(_scratch)}, config(rx_ceiling)},
          _bus{0x42, remote::kMaxTransferRx, frequency},
          _accessor{_bus, i2c::MasterAccessConfig{}},
          _adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()}
    {
        _handler.server = &_server;
        _server.setBusCreateHandler(&CapabilityBusCreatePeer::onBusCreate, this);
        _adapter.setHandler(&remote::RemoteServerHandler::handler, &_handler);
        _adapter.setPollHandler(&remote::RemoteServerHandler::poll, &_handler);
    }
    result_t<size_t> runLegacyDiscardCreate(uint8_t id)
    {
        uint8_t bytes[remote::kMaxScriptSize];
        data::MemorySink script{bytes, sizeof(bytes)};
        bytecode::BytecodeEncoder encoder{script};
        const uint8_t pins[] = {22, 0, 21, 0};
        auto e = encoder.busCreate(types::bus_kind_t::I2C, id, bytecode::kDiscardStoreId, {pins, sizeof(pins)});
        if (e.has_value()) e = encoder.end();
        if (!e.has_value()) return m5::stl::make_unexpected(e.error());
        auto ran = _server.runner().run({bytes, script.written()});
        if (!ran.has_value()) return m5::stl::make_unexpected(ran.error());
        return _server.runner().storedCount();
    }

private:
    static remote::Server::Config config(uint32_t ceiling)
    {
        remote::Server::Config cfg;
        cfg.max_transfer_rx = ceiling;
        return cfg;
    }
    static result_t<void> onBusCreate(void* ctx, bool create, types::bus_kind_t kind, uint8_t id, data::ConstDataSpan)
    {
        auto& p = *static_cast<CapabilityBusCreatePeer*>(ctx);
        if (kind != types::bus_kind_t::I2C) return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
        if (create) return p._server.runner().registerI2C(id, p._accessor);
        p._server.runner().unregisterI2C(id);
        return {};
    }
    uint8_t _scratch[remote::kMaxScriptSize];
    remote::Server _server;
    remote::RemoteServerHandler _handler;
    PatternI2CBus _bus;
    i2c::MasterAccessor _accessor;
    remote::RemoteServerAdapter _adapter;
};

struct RemoteConfigCompatHarness {
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    DynamicBusCreatePeer peer{pair};
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};

    RemoteConfigCompatHarness()
    {
        session.setPeerPoll(
            [](void* ctx) {
                auto* p = static_cast<SessionPair*>(ctx);
                p->pump();
            },
            &pair);
    }
};

// Mimics the POSIX UART transport's write coalescing (`Bus_posix`, sized
// for I2S remote-audio throughput): small writes sit buffered
// until either the buffer would overflow, or a read is attempted on this
// same connection ("flush-before-read", real UART reads and writes share
// one `Bus_posix` instance). Couples one outgoing wire (buffered) with one
// incoming wire (whose peek triggers the flush) to reproduce that pairing.
class CoalescingWire {
public:
    CoalescingWire(data::Sink& real_out, data::Source& real_in) : _out{&real_out}, _in{&real_in}
    {
    }

    void flush()
    {
        if (_used == 0) {
            return;
        }
        auto rsv = _out->reserve(_used);
        if (rsv.has_value() && rsv.value().size > 0) {
            size_t n = rsv.value().size < _used ? rsv.value().size : _used;
            ::memcpy(rsv.value().data, _buf, n);
            (void)_out->commit(n);
        }
        _used = 0;
    }

    result_t<data::DataSpan> reserveWrite(size_t max_len)
    {
        if (_used >= sizeof(_buf)) {
            flush();
        }
        size_t avail = sizeof(_buf) - _used;
        size_t n     = max_len < avail ? max_len : avail;
        return data::DataSpan{_buf + _used, n};
    }
    result_t<void> commitWrite(size_t n)
    {
        _used += n;
        if (_used >= kCoalesceCap) {
            flush();
        }
        return {};
    }

    result_t<data::ConstDataSpan> peekRead(size_t max_len)
    {
        flush();  // flush-before-read, mirroring Bus_posix::read()
        return _in->peek(max_len);
    }
    result_t<void> advanceRead(size_t n)
    {
        return _in->advance(n);
    }
    bool eofRead() const
    {
        return _in->eof();
    }

private:
    static constexpr size_t kCoalesceCap = 4096;
    data::Sink* _out;
    data::Source* _in;
    uint8_t _buf[4096];
    size_t _used = 0;
};

class CoalescingSink : public data::Sink {
public:
    explicit CoalescingSink(CoalescingWire& w) : _w{&w}
    {
    }
    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        return _w->reserveWrite(max_len);
    }
    result_t<void> commit(size_t n) override
    {
        return _w->commitWrite(n);
    }
    bool closed() const override
    {
        return false;
    }

private:
    CoalescingWire* _w;
};

class CoalescingSource : public data::Source {
public:
    explicit CoalescingSource(CoalescingWire& w) : _w{&w}
    {
    }
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        return _w->peekRead(max_len);
    }
    result_t<void> advance(size_t n) override
    {
        return _w->advanceRead(n);
    }
    bool eof() const override
    {
        return _w->eofRead();
    }

private:
    CoalescingWire* _w;
};

static data::ConstDataSpan findInstructionPayload(data::ConstDataSpan script, bytecode::OpCode opcode)
{
    while (script.size != 0) {
        const auto length = bytecode::decodeLenVar(script);
        if (!length.valid || length.consumed == 0 || length.consumed > script.size || length.value == 0 ||
            length.value > script.size - length.consumed) {
            return {};
        }
        const auto* instruction = script.data + length.consumed;
        if (*instruction == static_cast<uint8_t>(opcode)) {
            return {instruction + 1, length.value - 1};
        }
        const auto consumed = length.consumed + length.value;
        script              = {script.data + consumed, script.size - consumed};
    }
    return {};
}

// Serializer/cache unit tests only: this peer captures bytecode and supplies
// terminal reports, without modeling HAL execution. HAL integration tests use
// Server + RemoteServerHandler + RemoteServerAdapter below.
struct ScriptCapturePeer {
    data::MuxFrameEncoder* enc = nullptr;
    std::vector<std::vector<uint8_t>> requests;
    bool fail_next_request = false;

    explicit ScriptCapturePeer(data::MuxFrameEncoder& e) : enc{&e}
    {
    }

    void handle(const frame::View& view)
    {
        if (view.kind == frame::Kind::HelloReq) {
            uint8_t caps[] = {remote::kProtocolVersion,
                              remote::kHelloFlagWaitAndOutcome,
                              0,
                              6,
                              remote::kHelloExtensionWaitAndOutcome,
                              4,
                              0xe8,
                              3,
                              0,
                              0};
            (void)enc->writeFrame(frame::Kind::HelloResp, view.b3, {caps, sizeof(caps)});
            return;
        }
        if (view.kind != frame::Kind::Request) {
            return;
        }
        requests.emplace_back(view.payload.data, view.payload.data + view.payload.size);

        uint8_t resp_buf[frame::kMaxPayload];
        data::MemorySink resp_sink{resp_buf, sizeof(resp_buf)};
        bytecode::BytecodeEncoder resp{resp_sink};
        const error::error_t status = fail_next_request ? error::error_t::IO_ERROR : error::error_t::OK;
        fail_next_request           = false;
        result_t<void> r;
        if (!error::isError(status)) {
            const auto stream = findInstructionPayload(view.payload, bytecode::OpCode::BusStreamTransfer);
            if (stream.size >= 12) {
                // Model a peer that accepts the complete request. The two
                // little-endian lengths have the same encoding in its reply.
                r = resp.storeData(remote::kDefaultStoreId, {stream.data + 4, 8});
            }
        }
        if (r.has_value()) r = resp.reportComplete(status);
        if (r.has_value()) r = resp.reportOutcome(bus::TransferResult<void>::failure(status, bus::EndState::NotRun));
        if (r.has_value()) {
            r = resp.end();
        }
        if (r.has_value()) {
            (void)enc->writeFrame(frame::Kind::Response, view.b3, {resp_buf, resp_sink.written()});
        }
    }

    static void onFrame(void* ctx, const frame::View& view)
    {
        static_cast<ScriptCapturePeer*>(ctx)->handle(view);
    }
};

static void attachScriptCapturePeer(SessionPair& pair, ScriptCapturePeer& peer, remote::RemoteSession& session)
{
    pair.dec_b.setFrameHandler(&ScriptCapturePeer::onFrame, &peer);
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            p->pump();
        },
        &pair);
}

static void attachRealServer(remote::RemoteSession& session, remote::RemoteServerAdapter& adapter,
                             remote::RemoteServerHandler& handler, remote::Server& server)
{
    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);
}

static std::vector<uint8_t> withoutIntervalInstruction(const std::vector<uint8_t>& script)
{
    std::vector<uint8_t> stable;
    size_t offset = 0;
    while (offset < script.size()) {
        auto size = bytecode::decodeLenVar({script.data() + offset, script.size() - offset});
        if (!size.valid || size.consumed == 0) return script;
        const auto total = size.consumed + size.value;
        if (total > script.size() - offset) return script;
        if (size.value == 0 || script[offset + size.consumed] != static_cast<uint8_t>(bytecode::OpCode::BusWait)) {
            stable.insert(stable.end(), script.begin() + offset, script.begin() + offset + total);
        }
        offset += total;
    }
    return stable;
}

static std::vector<uint8_t> writtenBytes(const uint8_t* buf, size_t len)
{
    return std::vector<uint8_t>{buf, buf + len};
}

template <typename Config>
static std::vector<uint8_t> expectedConfigScript(uint8_t bus_id, const Config& cfg)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.configure(bus_id, cfg);
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

template <typename Desc>
static std::vector<uint8_t> expectedAtomicTransferScript(uint8_t bus_id, const Desc& desc, data::ConstDataSpan tx,
                                                         size_t rx_len)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.transfer(bus_id, desc, tx, rx_len, remote::kDefaultStoreId);
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

static std::vector<uint8_t> expectedSpiBeginScript(uint8_t bus_id, const spi::MasterAccessConfig& cfg)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.configure(bus_id, cfg);
    if (r.has_value()) {
        r = enc.busBeginTransaction(types::bus_kind_t::SPI, bus_id);
    }
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

static std::vector<uint8_t> expectedSpiEndScript(uint8_t bus_id)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.busEndTransaction(types::bus_kind_t::SPI, bus_id);
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

static std::vector<uint8_t> expectedUartStreamScript(uint8_t bus_id, uint8_t stream_id, const uart::AccessConfig& cfg,
                                                     size_t tx_len, size_t rx_len)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.configure(bus_id, cfg);
    if (r.has_value()) {
        r = enc.streamTransfer(types::bus_kind_t::UART, bus_id, stream_id, static_cast<uint32_t>(tx_len),
                               static_cast<uint32_t>(rx_len), {});
    }
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

static std::vector<uint8_t> expectedI2sStreamScript(uint8_t bus_id, uint8_t stream_id, const i2s::AccessConfig& cfg,
                                                    size_t tx_len, size_t rx_len)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.i2sConfig(bus_id, cfg);
    if (r.has_value()) {
        r = enc.streamTransfer(types::bus_kind_t::I2S, bus_id, stream_id, static_cast<uint32_t>(tx_len),
                               static_cast<uint32_t>(rx_len), {});
    }
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

static bool scriptContainsOpcode(const std::vector<uint8_t>& script, bytecode::OpCode opcode)
{
    return findInstructionPayload({script.data(), script.size()}, opcode).data != nullptr;
}

TEST(MuxRemoteCallbackLifetime, SessionAndAdapterUnregisterFromALongerLivedDecoder)
{
    // Both classes hand the decoder a raw `this` at construction. The decoder
    // belongs to the caller and can outlive them, so a registration left
    // behind is a pump() away from calling into freed storage. clearing is
    // observable without touching dead memory: nothing may still answer to
    // the destroyed object's address.
    SessionPair pair;
    void* session_addr = nullptr;
    {
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        session_addr = &session;
        // The constructor registered; prove that before relying on it below.
        EXPECT_TRUE(pair.dec_a.clearFrameHandler(session_addr)) << "the session did not register itself";
        EXPECT_TRUE(pair.dec_a.clearStaleDataObserver(session_addr));
        pair.dec_a.setFrameHandler([](void*, const frame::View&) {}, session_addr);
        pair.dec_a.setStaleDataObserver([](void*, uint8_t) {}, session_addr);
    }
    // Comparing the address is safe; dereferencing it would not be. A `true`
    // here means the decoder would still have dispatched into dead storage.
    EXPECT_FALSE(pair.dec_a.clearFrameHandler(session_addr))
        << "the decoder still holds the destroyed session as its frame-handler context";
    EXPECT_FALSE(pair.dec_a.clearStaleDataObserver(session_addr))
        << "the decoder still holds the destroyed session as its stale-data context";

    void* adapter_addr = nullptr;
    {
        remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
        adapter_addr = &adapter;
        EXPECT_TRUE(pair.dec_b.clearFrameHandler(adapter_addr)) << "the adapter did not register itself";
        pair.dec_b.setFrameHandler([](void*, const frame::View&) {}, adapter_addr);
    }
    EXPECT_FALSE(pair.dec_b.clearFrameHandler(adapter_addr))
        << "the decoder still holds the destroyed adapter as its frame-handler context";
}

TEST(MuxRemoteCallbackLifetime, TeardownKeepsASuccessorRegistration)
{
    // Why the clear is conditional: an unconditional one would unhook whoever
    // registered after the dying object, which is exactly the handover a
    // reconnect performs.
    SessionPair pair;
    struct Successor {
        uint32_t frames = 0;
    } successor;

    {
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        pair.dec_a.setFrameHandler([](void* ctx, const frame::View&) { ++static_cast<Successor*>(ctx)->frames; },
                                   &successor);
        pair.dec_a.setStaleDataObserver([](void*, uint8_t) {}, &successor);
    }

    // The successor is still the registered context after the session died.
    const uint8_t payload[] = {0x01, 0x02};
    ASSERT_TRUE(pair.enc_b.writeFrame(frame::Kind::Response, 0, {payload, sizeof(payload)}).has_value());
    pair.pump();
    EXPECT_EQ(successor.frames, 1u) << "the destructor unhooked a registration it did not own";
    EXPECT_TRUE(pair.dec_a.clearStaleDataObserver(&successor));
}

TEST(MuxRemoteSession, RequestResponseRoundtrip)
{
    SessionPair pair;

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            p->pump();
        },
        &pair);

    struct ServerCtx {
        data::MuxFrameEncoder* enc = nullptr;
    } server_ctx;
    server_ctx.enc = &pair.enc_b;

    pair.dec_b.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* s = static_cast<ServerCtx*>(ctx);
            if (view.kind == frame::Kind::Request) {
                uint8_t resp[] = {0xDE, 0xAD};
                (void)s->enc->writeFrame(frame::Kind::Response, view.b3, {resp, sizeof(resp)});
            }
        },
        &server_ctx);

    const uint8_t script[] = {0x00};
    auto r                 = session.request({script, sizeof(script)});
    ASSERT_TRUE(r.has_value());

    auto resp = session.lastResponse();
    ASSERT_EQ(resp.size, 2u);
    EXPECT_EQ(resp.data[0], 0xDE);
    EXPECT_EQ(resp.data[1], 0xAD);
}

TEST(MuxRemoteSession, RequestNoResponseFlushesCoalescingTransport)
{
    SessionPair pair;

    // Wrap A's outgoing wire (wire_ab) and incoming wire (wire_ba) with a
    // coalescing transport so this test reproduces the real POSIX UART
    // pairing: reading flushes pending writes on the same connection.
    CoalescingWire wire{pair.wire_ab.sink(), pair.wire_ba.source()};
    CoalescingSink coalescing_sink{wire};
    CoalescingSource coalescing_source{wire};

    remote::RemoteSession session{pair.enc_a, pair.dec_a, coalescing_source, coalescing_sink};

    const uint8_t script[] = {0x00};
    auto r                 = session.requestNoResponse({script, sizeof(script)});
    ASSERT_TRUE(r.has_value());

    // The frame must reach the peer's wire on its own. A regression here
    // (a bare flushTx() with no read-side pump) leaves fire-and-forget
    // writes stranded in the coalescing buffer until some unrelated later
    // read happens to flush them — this is what made plain `gpio wr`
    // silently never reach the device on a generic-server Core2
    // (HIL finding; `gpio mode`/`gpio rawrd` use request(),
    // which always follows with a blocking read and so never hit this).
    auto peeked = pair.wire_ab.source().peek(64);
    ASSERT_TRUE(peeked.has_value());
    EXPECT_GT(peeked.value().size, 0u);
}

TEST(MuxRemoteSession, ResetFlushesCoalescingTransport)
{
    SessionPair pair;

    CoalescingWire wire{pair.wire_ab.sink(), pair.wire_ba.source()};
    CoalescingSink coalescing_sink{wire};
    CoalescingSource coalescing_source{wire};

    remote::RemoteSession session{pair.enc_a, pair.dec_a, coalescing_source, coalescing_sink};

    auto r = session.reset();
    ASSERT_TRUE(r.has_value());

    // Reset is also fire-and-forget. It must not be stranded in the same
    // coalescing buffer path that previously broke requestNoResponse().
    auto peeked = pair.wire_ab.source().peek(64);
    ASSERT_TRUE(peeked.has_value());
    EXPECT_GT(peeked.value().size, 0u);
}

TEST(MuxRemoteSession, HelloRoundtrip)
{
    SessionPair pair;

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            p->pump();
        },
        &pair);

    struct ServerCtx {
        data::MuxFrameEncoder* enc = nullptr;
    } server_ctx;
    server_ctx.enc = &pair.enc_b;

    pair.dec_b.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* s = static_cast<ServerCtx*>(ctx);
            if (view.kind == frame::Kind::HelloReq) {
                uint8_t caps[] = {remote::kProtocolVersion,
                                  remote::kHelloFlagWaitAndOutcome,
                                  0,
                                  6,
                                  remote::kHelloExtensionWaitAndOutcome,
                                  4,
                                  0xe8,
                                  3,
                                  0,
                                  0};
                (void)s->enc->writeFrame(frame::Kind::HelloResp, view.b3, {caps, sizeof(caps)});
            }
        },
        &server_ctx);

    auto r = session.hello();
    ASSERT_TRUE(r.has_value());

    auto resp = session.lastResponse();
    ASSERT_EQ(resp.size, 10u);
    EXPECT_EQ(resp.data[0], remote::kProtocolVersion);
    EXPECT_TRUE(session.peerWaitOutcome());
    EXPECT_EQ(session.peerIntervalLimitMs(), 1000u);
}

TEST(MuxRemoteSession, PingRoundtrip)
{
    SessionPair pair;

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            p->pump();
        },
        &pair);

    struct ServerCtx {
        data::MuxFrameEncoder* enc = nullptr;
    } server_ctx;
    server_ctx.enc = &pair.enc_b;

    pair.dec_b.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* s = static_cast<ServerCtx*>(ctx);
            if (view.kind == frame::Kind::Ping) {
                (void)s->enc->writeFrame(frame::Kind::Pong, view.b3, {});
            }
        },
        &server_ctx);

    auto r = session.ping();
    ASSERT_TRUE(r.has_value());
}

TEST(RemoteTransferWire, BusRemoteScriptsMatchLegacyOpcodeBytes)
{
    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        i2c::Bus_remote bus{session, 0, i2c::IBusConfig{}};
        i2c::MasterAccessConfig cfg{};
        cfg.freq                   = 400000;
        cfg.stall_limit            = ::m5::hal::v2::bus::WaitFor::ms(33);
        cfg.address                = 0x52;
        cfg.use_restart            = true;
        cfg.register_address_bytes = 1;
        i2c::TransferDesc desc;
        desc.prefix_len = 2;
        desc.prefix[0]  = 0x10;
        desc.prefix[1]  = 0x20;
        uint8_t tx[]    = {0xA1, 0xA2, 0xA3};
        uint8_t rx[4]   = {};
        data::MemorySource src{tx, sizeof(tx)};
        data::MemorySink dst{rx, sizeof(rx)};

        auto r = transferI2cThroughAccessor(bus, cfg, desc, &src, sizeof(tx), &dst, sizeof(rx));
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
        ASSERT_EQ(peer.requests.size(), 2u);
        EXPECT_EQ(withoutIntervalInstruction(peer.requests[0]), expectedConfigScript(0, cfg));
        EXPECT_EQ(withoutIntervalInstruction(peer.requests[1]),
                  expectedAtomicTransferScript(0, desc, {tx, sizeof(tx)}, sizeof(rx)));
    }

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        spi::Bus_remote bus{session, 1};
        spi::MasterAccessConfig cfg{};
        spi::TransferDesc desc;
        desc.dc_level_valid = true;
        desc.dc_level       = false;
        desc.command        = 0x11223344;
        desc.address        = 0x55667788;
        desc.command_bytes  = 2;
        desc.address_bytes  = 3;
        desc.dummy_cycles   = 5;
        uint8_t tx[]        = {0x01, 0x02};
        uint8_t rx[2]       = {};
        spi::MasterAccessor accessor{bus, cfg};
        auto begun = accessor.beginAccess(::m5::hal::v2::bus::WaitFor::ms(1000));
        ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
        auto r = accessor.transfer(desc, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{rx, sizeof(rx)});
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
        auto ended = accessor.endAccess();
        ASSERT_TRUE(m5hal_test_support::resultCompleted(ended)) << "err=" << error::toString(m5hal_test_support::resultOperation(ended));
        ASSERT_EQ(peer.requests.size(), 3u);
        EXPECT_EQ(withoutIntervalInstruction(peer.requests[0]), expectedSpiBeginScript(1, cfg));
        EXPECT_EQ(withoutIntervalInstruction(peer.requests[1]),
                  expectedAtomicTransferScript(1, desc, {tx, sizeof(tx)}, sizeof(rx)));
        EXPECT_EQ(withoutIntervalInstruction(peer.requests[2]), expectedSpiEndScript(1));
    }

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        i2s::Bus_remote bus{session, 2};
        i2s::AccessConfig cfg{};
        cfg.sample_rate_hz  = 44100;
        cfg.write_timeout   = m5::hal::v2::bus::WaitFor::ms(91);
        cfg.read_timeout    = m5::hal::v2::bus::WaitFor::ms(92);
        cfg.bits_per_sample = 16;
        cfg.channels        = 2;
        uint8_t tx[]        = {0x31, 0x32, 0x33, 0x34};
        uint8_t rx[3]       = {};
        data::MemorySource src{tx, sizeof(tx)};
        data::MemorySink dst{rx, sizeof(rx)};

        i2s::Accessor accessor{bus, cfg};
        auto r = accessor.transfer(src, sizeof(tx), dst, sizeof(rx));
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
        EXPECT_EQ(r->tx, sizeof(tx));
        EXPECT_EQ(r->rx, sizeof(rx));
        ASSERT_EQ(peer.requests.size(), 2u);
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusStreamTransfer));
    }

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        uart::Bus_remote bus{session, 3, uart::IBusConfig{}};
        uart::AccessConfig cfg{};
        cfg.baud_rate          = 115200;
        cfg.first_byte_timeout = m5::hal::v2::bus::WaitFor::ms(21);
        cfg.inter_byte_timeout = m5::hal::v2::bus::WaitFor::ms(22);
        cfg.write_timeout      = m5::hal::v2::bus::WaitFor::ms(23);
        cfg.data_bits          = 7;
        cfg.stop_bits          = 2;
        cfg.parity             = uart::parity_t::Even;
        cfg.invert             = true;
        uint8_t tx[]           = {0x51, 0x52, 0x53};
        uint8_t rx[6]          = {};
        data::MemorySource src{tx, sizeof(tx)};
        data::MemorySink dst{rx, sizeof(rx)};

        uart::Accessor accessor{bus, cfg};
        auto r = accessor.transfer(src, sizeof(tx), dst, sizeof(rx));
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
        EXPECT_EQ(r->tx, sizeof(tx));
        EXPECT_EQ(r->rx, sizeof(rx));
        ASSERT_EQ(peer.requests.size(), 2u);
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusStreamTransfer));
    }
}

TEST(RemoteTransferWire, SPIAccessKeepsLegacyB4TransferB5Sequence)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    spi::Bus_remote bus{session, 1};
    spi::MasterAccessConfig cfg{};
    cfg.pin_cs = 5;
    spi::MasterAccessor accessor{bus, cfg};
    spi::TransferDesc desc;
    const uint8_t tx[] = {0x11, 0x22};

    ASSERT_TRUE(accessor.beginAccess(::m5::hal::v2::bus::WaitFor::ms(1000)).has_value());
    auto transferred = accessor.transfer(desc, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{});
    ASSERT_TRUE(transferred.has_value()) << "err=" << error::toString(transferred.error());
    ASSERT_TRUE(accessor.endAccess().has_value());

    ASSERT_EQ(peer.requests.size(), 3u);
    EXPECT_EQ(withoutIntervalInstruction(peer.requests[0]), expectedSpiBeginScript(1, cfg));
    EXPECT_EQ(withoutIntervalInstruction(peer.requests[1]), expectedAtomicTransferScript(1, desc, {tx, sizeof(tx)}, 0));
    EXPECT_EQ(withoutIntervalInstruction(peer.requests[2]), expectedSpiEndScript(1));
}

TEST(RemoteTransferWire, UartI2sProxiesRejectUnboundSessionAndNullArguments)
{
    uart::AccessConfig ucfg{};
    i2s::AccessConfig icfg{};
    uint8_t buf[4] = {};
    data::MemorySource src{buf, sizeof(buf)};
    data::MemorySink dst{buf, sizeof(buf)};

    {
        // A proxy without a session must fail loudly, not report success.
        uart::Bus_remote uart_bus;
        i2s::Bus_remote i2s_bus;
        uart::TxAccessor uart_tx{uart_bus, ucfg};
        uart::RxAccessor uart_rx{uart_bus, ucfg};
        i2s::TxAccessor i2s_tx{i2s_bus, icfg};
        i2s::RxAccessor i2s_rx{i2s_bus, icfg};
        auto uw = uart_tx.write(src, sizeof(buf));
        ASSERT_FALSE(uw.has_value());
        EXPECT_EQ(uw.error(), error::error_t::INVALID_STATE);
        auto ur = uart_rx.read(dst, sizeof(buf));
        ASSERT_FALSE(ur.has_value());
        EXPECT_EQ(ur.error(), error::error_t::INVALID_STATE);
        auto iw = i2s_tx.write(src, sizeof(buf));
        ASSERT_FALSE(iw.has_value());
        EXPECT_EQ(iw.error(), error::error_t::INVALID_STATE);
        auto ir = i2s_rx.read(dst, sizeof(buf));
        ASSERT_FALSE(ir.has_value());
        EXPECT_EQ(ir.error(), error::error_t::INVALID_STATE);
    }

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        uart::Bus_remote uart_bus{session, 0, uart::IBusConfig{}};
        i2s::Bus_remote i2s_bus{session, 1};
        uart::TxAccessor uart_tx{uart_bus, ucfg};
        uart::RxAccessor uart_rx{uart_bus, ucfg};
        i2s::TxAccessor i2s_tx{i2s_bus, icfg};
        i2s::RxAccessor i2s_rx{i2s_bus, icfg};

        // A nonzero length with a null Source/Sink is an API contract
        // violation, not an empty transfer.
        auto uw = uart_tx.write(static_cast<const uint8_t*>(nullptr), sizeof(buf));
        ASSERT_FALSE(uw.has_value());
        EXPECT_EQ(uw.error(), error::error_t::INVALID_ARGUMENT);
        auto ur = uart_rx.read(static_cast<uint8_t*>(nullptr), sizeof(buf));
        ASSERT_FALSE(ur.has_value());
        EXPECT_EQ(ur.error(), error::error_t::INVALID_ARGUMENT);
        auto iw = i2s_tx.write(static_cast<const uint8_t*>(nullptr), sizeof(buf));
        ASSERT_FALSE(iw.has_value());
        EXPECT_EQ(iw.error(), error::error_t::INVALID_ARGUMENT);
        auto ir = i2s_rx.read(static_cast<uint8_t*>(nullptr), sizeof(buf));
        ASSERT_FALSE(ir.has_value());
        EXPECT_EQ(ir.error(), error::error_t::INVALID_ARGUMENT);

        // Zero length stays a no-op success and puts nothing on the wire.
        auto uz = uart_tx.write(src, 0);
        ASSERT_TRUE(uz.has_value());
        EXPECT_EQ(uz.value(), 0u);
        auto iz = i2s_rx.read(dst, 0);
        ASSERT_TRUE(iz.has_value());
        EXPECT_EQ(iz.value(), 0u);
        EXPECT_EQ(peer.requests.size(), 2u);
    }
}

TEST(RemoteTransferWire, ClosedSessionHandleMakesExistingProxyReturnClosed)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    auto handle = std::make_shared<remote::RemoteSessionHandle>();
    handle->bind(session);
    uart::Bus_remote bus{handle, 0, uart::IBusConfig{}};

    handle->close();
    uart::AccessConfig cfg{};
    uint8_t byte = 0x5A;
    data::MemorySource src{&byte, 1};
    uart::TxAccessor accessor{bus, cfg};
    auto written = accessor.write(src, 1);
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::CLOSED);
    EXPECT_FALSE(src.eof());

    i2c::Bus_remote i2c_bus{handle, 1, i2c::IBusConfig{}};
    i2c::MasterAccessConfig i2c_cfg{};
    i2c::TransferDesc desc;
    data::MemorySource i2c_src{&byte, 1};
    auto transferred = transferI2cThroughAccessor(i2c_bus, i2c_cfg, desc, &i2c_src, 1, nullptr, 0);
    ASSERT_FALSE(transferred.has_value());
    EXPECT_EQ(transferred.error(), error::error_t::CLOSED);
    EXPECT_FALSE(i2c_src.eof());
}

TEST(RemoteTransferWire, HeterogeneousProxiesSerializeOneInflightSession)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);
    auto handle = std::make_shared<remote::RemoteSessionHandle>();
    handle->bind(session);
    uart::Bus_remote uart_bus{handle, 0, uart::IBusConfig{}};
    i2s::Bus_remote i2s_bus{handle, 1, i2s::IBusConfig{}};
    uart::AccessConfig uart_cfg{};
    i2s::AccessConfig i2s_cfg{};
    std::atomic<bool> start{false};
    std::atomic<bool> uart_ok{false};
    std::atomic<bool> i2s_ok{false};

    std::thread uart_thread{[&] {
        uint8_t payload[] = {0x11, 0x12};
        data::MemorySource src{payload, sizeof(payload)};
        uart::TxAccessor accessor{uart_bus, uart_cfg};
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        uart_ok.store(accessor.write(src, sizeof(payload)).has_value(), std::memory_order_release);
    }};
    std::thread i2s_thread{[&] {
        uint8_t payload[] = {0x21, 0x22};
        data::MemorySource src{payload, sizeof(payload)};
        i2s::TxAccessor accessor{i2s_bus, i2s_cfg};
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        i2s_ok.store(accessor.write(src, sizeof(payload)).has_value(), std::memory_order_release);
    }};

    start.store(true, std::memory_order_release);
    uart_thread.join();
    i2s_thread.join();
    EXPECT_TRUE(uart_ok.load(std::memory_order_acquire));
    EXPECT_TRUE(i2s_ok.load(std::memory_order_acquire));
    ASSERT_EQ(peer.requests.size(), 4u);
    size_t stream_requests = 0;
    for (const auto& request : peer.requests) {
        stream_requests += scriptContainsOpcode(request, bytecode::OpCode::BusStreamTransfer) ? 1u : 0u;
    }
    EXPECT_EQ(stream_requests, 2u);
}

TEST(RemoteI2cLock, UsesCommonTimedMutexContract)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    i2c::Bus_remote bus{session, 0, i2c::IBusConfig{}};
    i2c::MasterAccessConfig cfg{};
    i2c::MasterAccessor first{bus, cfg};
    i2c::MasterAccessor second{bus, cfg};
    std::atomic<bool> first_locked{false};
    std::atomic<bool> release_first{false};
    std::atomic<bool> holder_ok{false};

    std::thread holder{[&] {
        auto locked = first.beginAccess(::m5::hal::v2::bus::WaitFor::ms(0));
        holder_ok.store(locked.has_value(), std::memory_order_release);
        first_locked.store(true, std::memory_order_release);
        while (!release_first.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        if (locked.has_value()) {
            holder_ok.store(first.endAccess().has_value(), std::memory_order_release);
        }
    }};

    while (!first_locked.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    EXPECT_TRUE(holder_ok.load(std::memory_order_acquire));
    auto blocked                 = second.beginAccess(::m5::hal::v2::bus::WaitFor::ms(10));
    const bool timed_out         = !blocked.has_value();
    error::error_t blocked_error = timed_out ? blocked.error() : error::error_t::OK;
    if (blocked.has_value()) {
        (void)second.endAccess();
    }
    release_first.store(true, std::memory_order_release);
    holder.join();
    EXPECT_TRUE(timed_out);
    EXPECT_EQ(blocked_error, error::error_t::TIMEOUT_ERROR);
    ASSERT_TRUE(holder_ok.load(std::memory_order_acquire));

    auto acquired = second.beginAccess(::m5::hal::v2::bus::WaitFor::ms(50));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    auto unlocked = second.endAccess();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(unlocked)) << "err=" << error::toString(m5hal_test_support::resultOperation(unlocked));
}

TEST(RemoteBackend, ProxyLastOwnerBestEffortReleasesPeerBus)
{
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    ASSERT_EQ(h.peer.create_count, 1u);
    ASSERT_EQ(h.peer.release_count, 0u);
    const auto legacy_caps = acquired.value()->capabilities();
    EXPECT_FALSE(legacy_caps.supports(bus::BusFeature::MasterTransfer));
    EXPECT_GT(legacy_caps.generation(), 0u);

    acquired.value().reset();
    EXPECT_EQ(h.peer.release_count, 1u);
}

TEST(RemoteBackend, LegacyDiscardBusCreateGetsNoCapabilityStoreFromNewRunner)
{
    SessionPair pair;
    CapabilityBusCreatePeer peer{pair};
    auto stored = peer.runLegacyDiscardCreate(0);
    ASSERT_TRUE(stored.has_value()) << "err=" << error::toString(stored.error());
    EXPECT_EQ(stored.value(), 0u);
}

TEST(RemoteBackend, CurrentServerMayAdvertiseEmptyInstanceCapabilities)
{
    // A current peer may have no optional instance limits to advertise.
    // Empty capabilities must not cause the host to invent provider limits.
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    const auto caps = acquired.value()->capabilities();
    EXPECT_FALSE(caps.supports(bus::BusFeature::MasterTransfer));
    EXPECT_FALSE(caps.limit(bus::BusLimit::MaxFrequencyHz).has_value());
    // With no provider Receive feature, the host leaves the RX limit unknown
    // instead of assuming that the framing maximum is executable.
    EXPECT_FALSE(caps.limit(bus::BusLimit::MaxAtomicRxBytes).has_value());
    EXPECT_GT(caps.generation(), 0u);
}

class IntervalOutcomeI2cBus : public i2c::IBus {
public:
    result_t<bus::WaitFor> maxStallLimit() const override
    {
        return bus::WaitFor::us(uint64_t{1} << 40);
    }
    size_t calls = 0;
    bus::Wait last_wait{bus::WaitForever{}};
    std::optional<bus::WaitFor> last_stall;
    bus::EndState ending        = bus::EndState::Released;
    error::error_t operation    = error::error_t::OK;
    error::error_t ending_error = error::error_t::OK;
    std::function<void()> on_wire;

protected:
    bus::CloseOutcome closeBackend() override
    {
        return bus::CloseOutcome::success();
    }
    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& ctx, const i2c::TransferDesc&,
                                   data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len) override
    {
        ++calls;
        last_wait                = ctx.runtime.budget;
        last_stall               = ctx.config.stall_limit;
        ctx.runtime.ending       = ending;
        ctx.runtime.ending_error = ending_error;
        ctx.runtime.stage = ending == bus::EndState::Stuck ? bus::TransferStage::Recover : bus::TransferStage::Data;
        _totals.clear();
        if (on_wire) on_wire();
        if (error::isError(operation)) return m5::stl::make_unexpected(operation);
        while (src && _totals.tx < tx_len) {
            auto span = src->peek(tx_len - _totals.tx);
            if (!span.has_value()) return m5::stl::make_unexpected(span.error());
            if (span->size == 0) break;
            auto advanced = src->advance(span->size);
            if (!advanced.has_value()) return m5::stl::make_unexpected(advanced.error());
            _totals.tx += span->size;
        }
        if (dst && rx_len != 0) {
            auto span = dst->reserve(rx_len);
            if (!span.has_value()) return m5::stl::make_unexpected(span.error());
            const auto count = std::min(rx_len, span->size);
            std::memset(span->data, 0x5a, count);
            auto committed = dst->commit(count);
            if (!committed.has_value()) return m5::stl::make_unexpected(committed.error());
            _totals.rx = count;
        }
        return {};
    }
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
    {
        return _totals;
    }

private:
    bus::TransferTotals _totals{};
};
struct RemoteIntervalHarness {
    IntervalOutcomeI2cBus physical;
    i2c::MasterAccessor physical_accessor{physical, i2c::MasterAccessConfig{}};
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server;
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};
    static remote::Server::Config config(uint32_t maximum)
    {
        remote::Server::Config cfg;
        cfg.max_bus_timeout_ms = maximum;
        return cfg;
    }
    explicit RemoteIntervalHarness(uint32_t maximum = 1000) : server{{scratch, sizeof(scratch)}, config(maximum)}
    {
        attachRealServer(session, adapter, handler, server);
        server.setBusCreateHandler(
            [](void* ctx, bool create, types::bus_kind_t kind, uint8_t id, data::ConstDataSpan) -> result_t<void> {
                auto& h = *static_cast<RemoteIntervalHarness*>(ctx);
                if (kind != types::bus_kind_t::I2C) return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
                if (create) return h.server.runner().registerI2C(id, h.physical_accessor);
                h.server.runner().unregisterI2C(id);
                return {};
            },
            this);
    }
    auto acquire()
    {
        return hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    }
};
class RemoteIntervalAccessor : public i2c::MasterAccessor {
public:
    using i2c::MasterAccessor::MasterAccessor;
    bus::OperationContext<i2c::MasterAccessConfig>& context()
    {
        return _context;
    }
};

TEST(RemoteInterval, I2cGatherCannotEnqueueAfterTheLocalWaitExpires)
{
    RemoteIntervalHarness h;
    auto acquired = h.acquire();
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    i2c::MasterAccessConfig cfg{};
    cfg.lock_wait = bus::WaitFor::ms(500);
    cfg.address   = 0x3C;
    RemoteIntervalAccessor accessor{**acquired, cfg};

    // Let the first case expire before configure. Prime the cache before
    // the second case so that its first outbound request would transfer data.
    for (bool warmed : {false, true}) {
        if (warmed) {
            const uint8_t value = 0x42;
            auto first = accessor.write(&value, 1);
            ASSERT_TRUE(first.has_value()) << error::toString(first.error());
        }
        class ExpiringSource : public data::MemorySource {
        public:
            ExpiringSource(data::ConstDataSpan span, bus::OperationRuntime& runtime)
                : data::MemorySource{span}, _runtime{runtime}
            {
            }

            result_t<data::ConstDataSpan> peek(size_t count) override
            {
                _runtime.queue_started_us -= 1000000;
                return data::MemorySource::peek(count);
            }

        private:
            bus::OperationRuntime& _runtime;
        };
        const uint8_t value = 0x43;
        ExpiringSource source{{&value, 1}, accessor.context().runtime};
        const size_t calls = h.physical.calls;
        auto expired = accessor.write(source, 1);
        ASSERT_FALSE(expired.has_value());
        EXPECT_EQ(expired.error(), error::error_t::TIMEOUT_ERROR);
        EXPECT_EQ(h.physical.calls, calls);
    }
}

TEST(RemoteInterval, PeerAdmissionAndHostCompletionHaveSeparateBudgets)
{
    for (bus::Wait wait : {bus::Wait{bus::WaitForever{}}, bus::Wait{bus::WaitFor::ms(5000)}}) {
        RemoteIntervalHarness h{20};
        auto acquired = h.acquire();
        ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
        i2c::MasterAccessConfig cfg;
        cfg.lock_wait = wait;
        cfg.stall_limit = bus::WaitFor::us(100003);
        cfg.address     = 0x42;
        i2c::MasterAccessor accessor{*acquired.value(), cfg};
        uint32_t response_timeout = 0;
        h.physical.on_wire        = [&] { response_timeout = h.session.getConfig().response_timeout_ms; };
        uint8_t received[2]{};
        auto result = accessor.read(received, sizeof(received));
        ASSERT_TRUE(m5hal_test_support::resultCompleted(result)) << m5hal_test_support::resultDescription(result);
        EXPECT_EQ(h.physical.calls, 1u);
        EXPECT_FALSE(h.physical.last_wait.forever());
        EXPECT_LE(h.physical.last_wait.microseconds(), 20000u);
        ASSERT_TRUE(h.physical.last_stall.has_value());
        EXPECT_EQ(h.physical.last_stall->microseconds(), 100003u);
        EXPECT_GT(response_timeout, 270u);
        EXPECT_LT(response_timeout, m5::hal::v2::types::TIMEOUT_FOREVER);
        EXPECT_EQ(received[0], 0x5a);
    }
}

TEST(RemoteInterval, PreservesAuthoritativeEndingAndUsableDataWhenOnlyEndingFails)
{
    for (auto ending : {bus::EndState::Released, bus::EndState::NotRun, bus::EndState::Unknown, bus::EndState::Stuck}) {
        RemoteIntervalHarness h;
        auto acquired = h.acquire();
        ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
        h.physical.ending       = ending;
        h.physical.ending_error = ending == bus::EndState::Stuck ? error::error_t::IO_ERROR : error::error_t::OK;
        i2c::MasterAccessConfig cfg{};
        i2c::MasterAccessor accessor{*acquired.value(), cfg};
        bus::ScopedAccess access{accessor};
        ASSERT_TRUE(access.has_value()) << error::toString(access.error());
        uint8_t received[2]{};
        auto result = accessor.read(received, sizeof(received));
        EXPECT_EQ(m5hal_test_support::resultOperation(result), error::error_t::OK);
        auto ended = access.finish();
        EXPECT_EQ(m5hal_test_support::resultError(ended), h.physical.ending_error);
        ASSERT_NE(m5hal_test_support::resultValuePointer(result), nullptr) << m5hal_test_support::resultDescription(result);
        EXPECT_EQ(*m5hal_test_support::resultValuePointer(result), 2u);
        EXPECT_EQ(received[1], 0x5a);
    }
}

TEST(RemoteInterval, ConfigurationRoundTripConsumesBudgetBeforeExecutionRequest)
{
    RemoteIntervalHarness h;
    auto acquired = h.acquire();
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    i2c::MasterAccessConfig cfg{};
    RemoteIntervalAccessor accessor{*acquired.value(), cfg};
    auto begun = accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    accessor.context().runtime.budget = bus::WaitFor::ms(100);
    std::pair<RemoteIntervalHarness*, RemoteIntervalAccessor*> state{&h, &accessor};
    h.session.setPeerPoll(
        [](void* ctx) {
            auto& s = *static_cast<std::pair<RemoteIntervalHarness*, RemoteIntervalAccessor*>*>(ctx);
            (void)s.first->adapter.service();
            s.second->context().runtime.started_us -= 1000000;
        },
        &state);
    auto result = accessor.write(data::ConstDataSpan{});
    EXPECT_EQ(m5hal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(accessor.context().runtime.ending, bus::EndState::NotRun);
    EXPECT_EQ(h.physical.calls, 0u);
    EXPECT_TRUE(accessor.endAccess().has_value());
    attachRealServer(h.session, h.adapter, h.handler, h.server);
}

TEST(RemoteInterval, CachedConfigurationStillSendsCurrentRemainder)
{
    RemoteIntervalHarness h;
    auto acquired = h.acquire();
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    i2c::MasterAccessConfig cfg{};
    RemoteIntervalAccessor accessor{*acquired.value(), cfg};
    auto begun = accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    accessor.context().runtime.budget = bus::WaitFor::ms(1000);
    auto first = accessor.write(data::ConstDataSpan{});
    ASSERT_TRUE(m5hal_test_support::resultCompleted(first)) << m5hal_test_support::resultDescription(first);
    accessor.context().runtime.started_us -= 500000;
    auto second = accessor.write(data::ConstDataSpan{});
    ASSERT_TRUE(m5hal_test_support::resultCompleted(second)) << m5hal_test_support::resultDescription(second);
    EXPECT_EQ(h.physical.calls, 2u);
    EXPECT_LE(h.physical.last_wait.microseconds(), 500000u);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(RemoteInterval, StaticRegistrationAcceptsLongAndInfiniteAccessWaits)
{
    for (bus::Wait wait : {bus::Wait{bus::WaitForever{}}, bus::Wait{bus::WaitFor::ms(5000)}}) {
        IntervalOutcomeI2cBus physical;
        i2c::MasterAccessConfig cfg;
        cfg.lock_wait = wait;
        i2c::MasterAccessor accessor{physical, cfg};
        uint8_t scratch[remote::kMaxScriptSize];
        remote::Server server{{scratch, sizeof(scratch)}};
        auto registered = server.registerI2C(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    }
}

TEST(RemoteBackend, RealServerCarriesWideI2cStallLimitToAcquiredBus)
{
    class WideStallBus : public PatternI2CBus {
    public:
        WideStallBus() : PatternI2CBus{0x42, 64}
        {
        }
        result_t<bus::WaitFor> maxStallLimit() const override
        {
            return bus::WaitFor::us(uint64_t{1} << 40);
        }
        bus::BusCapabilities capabilities() const override
        {
            return bus::detail::BusCapabilitiesBuilder{PatternI2CBus::capabilities()}
                .enable(bus::BusFeature::MasterStallLimitConfigurable)
                .build();
        }
    } physical;
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    i2c::MasterAccessor accessor{physical, i2c::MasterAccessConfig{}};
    struct Registration {
        remote::Server* server;
        i2c::MasterAccessor* accessor;
    } registration{&server, &accessor};
    server.setBusCreateHandler(
        [](void* ctx, bool create, types::bus_kind_t kind, uint8_t id, data::ConstDataSpan) -> result_t<void> {
            auto& r = *static_cast<Registration*>(ctx);
            if (kind != types::bus_kind_t::I2C) return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
            if (create) return r.server->runner().registerI2C(id, *r.accessor);
            r.server->runner().unregisterI2C(id);
            return {};
        },
        &registration);
    auto hello = session.hello();
    ASSERT_TRUE(hello.has_value()) << error::toString(hello.error());
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};
    auto acquired = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    auto maximum = acquired.value()->maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), uint64_t{1} << 40);
    EXPECT_TRUE(acquired.value()->capabilities().supports(bus::BusFeature::MasterStallLimitConfigurable));
}

TEST(RemoteBackend, DynamicBusCreateBindsInstanceCapabilityToSessionAndTransportLimits)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    CapabilityBusCreatePeer peer{pair, 400000, 64};
    session.setPeerPoll([](void* ctx) { static_cast<SessionPair*>(ctx)->pump(); }, &pair);
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};

    i2c::LogicalBusConfig logical = i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21);
    auto acquired = hal.I2C.acquire(logical);
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    i2c::IBusConfig portable = i2c::IBusConfig{}.setPinScl(22).setPinSda(21);
    auto reused = hal.I2C.acquire(portable);
    ASSERT_TRUE(reused.has_value()) << error::toString(reused.error());
    EXPECT_EQ(acquired->get(), reused->get());
    reused->reset();
    const auto snapshot            = acquired.value()->capabilities();
    const auto snapshot_generation = snapshot.generation();
    EXPECT_TRUE(snapshot.supports(bus::BusFeature::MasterTransfer));
    EXPECT_TRUE(snapshot.supports(bus::BusFeature::Transmit));
    EXPECT_TRUE(snapshot.supports(bus::BusFeature::Receive));
    EXPECT_GT(snapshot.generation(), 0u);
    auto frequency = snapshot.limit(bus::BusLimit::MaxFrequencyHz);
    ASSERT_TRUE(frequency.has_value());
    EXPECT_EQ(frequency.value(), 400000u);
    auto tx = snapshot.limit(bus::BusLimit::MaxAtomicTxBytes);
    auto rx = snapshot.limit(bus::BusLimit::MaxAtomicRxBytes);
    ASSERT_TRUE(tx.has_value());
    ASSERT_TRUE(rx.has_value());
    EXPECT_EQ(tx.value(), remote::kMaxAtomicI2CTxBase);
    EXPECT_EQ(rx.value(), 64u);

    acquired.value().reset();
    // Snapshot is an owned value and remains usable after remote release.
    EXPECT_TRUE(snapshot.supports(bus::BusFeature::MasterTransfer));
    EXPECT_EQ(snapshot.generation(), snapshot_generation);
}

TEST(RemoteServer, CapabilityRegistrationFailureCompensatesApplicationCreate)
{
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    struct Handler {
        size_t creates  = 0;
        size_t releases = 0;

        static result_t<void> call(void* ctx, bool create, types::bus_kind_t, uint8_t, data::ConstDataSpan)
        {
            auto& self = *static_cast<Handler*>(ctx);
            create ? ++self.creates : ++self.releases;
            // Deliberately do not register a runner binding. The Server's
            // capability-record step must fail and compensate this success.
            return {};
        }
    } handler;
    server.setBusCreateHandler(&Handler::call, &handler);

    uint8_t script_buf[64];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder encoder{script};
    ASSERT_TRUE(encoder.busCreate(types::bus_kind_t::I2C, 0, bytecode::kDiscardStoreId, {}).has_value());
    ASSERT_TRUE(encoder.end().has_value());
    uint8_t response_buf[64];
    data::MemorySink response{response_buf, sizeof(response_buf)};

    auto processed = server.processScript({script_buf, script.written()}, response);
    ASSERT_TRUE(processed.has_value()) << "err=" << error::toString(processed.error());
    EXPECT_EQ(processed.value(), error::error_t::INVALID_STATE);
    EXPECT_EQ(handler.creates, 1u);
    EXPECT_EQ(handler.releases, 1u);
    EXPECT_EQ(server.capabilityCount(), 0u);
}

TEST(RemoteBackend, ReconnectPublishesNewGenerationAndKeepsOldSnapshotImmutable)
{
    std::shared_ptr<i2c::IBus> old_bus;
    bus::BusCapabilities old_snapshot;

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        CapabilityBusCreatePeer peer{pair, 400000};
        session.setPeerPoll([](void* ctx) { static_cast<SessionPair*>(ctx)->pump(); }, &pair);
        remote::RemoteBackend backend{session};
        RemoteTestHal hal{&backend};

        auto acquired = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
        ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
        old_bus      = acquired.value();
        old_snapshot = old_bus->capabilities();
        session.sharedHandle()->close();
    }

    auto old_frequency = old_snapshot.limit(bus::BusLimit::MaxFrequencyHz);
    ASSERT_TRUE(old_frequency.has_value());
    EXPECT_EQ(old_frequency.value(), 400000u);

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;
    auto stale = transferI2cThroughAccessor(*old_bus, cfg, desc, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(stale.has_value());
    EXPECT_EQ(stale.error(), error::error_t::CLOSED);

    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    CapabilityBusCreatePeer peer{pair, 100000};
    session.setPeerPoll([](void* ctx) { static_cast<SessionPair*>(ctx)->pump(); }, &pair);
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};

    auto acquired = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    const auto new_snapshot = acquired.value()->capabilities();
    auto new_frequency      = new_snapshot.limit(bus::BusLimit::MaxFrequencyHz);
    ASSERT_TRUE(new_frequency.has_value());
    EXPECT_EQ(new_frequency.value(), 100000u);
    EXPECT_NE(new_snapshot.generation(), old_snapshot.generation());

    // A reconnect publishes a new value; it never mutates snapshots already handed out.
    EXPECT_EQ(old_snapshot.limit(bus::BusLimit::MaxFrequencyHz).value(), 400000u);
    EXPECT_NE(old_snapshot.generation(), new_snapshot.generation());
}

TEST(RemoteBackend, SpiFeatureIntentIsRejectedBeforeBusCreate)
{
    RemoteConfigCompatHarness h;
    spi::LogicalBusConfig cfg =
        spi::LogicalBusConfig{}.setPinClk(18).setPinMosi(23).setIntent(spi::requireMosiSharedRx());

    auto acquired = h.hal.SPI.acquire(cfg);
    ASSERT_FALSE(acquired.has_value());
    EXPECT_EQ(acquired.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(h.peer.create_count, 0u);
}

TEST(RemoteBackend, FailedDestructorReleaseQuarantinesBusId)
{
    RemoteConfigCompatHarness h;
    h.peer.fail_release = true;
    auto first          = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    ASSERT_EQ(h.peer.last_bus_id, 0u);

    first.value().reset();
    EXPECT_EQ(h.peer.release_count, 0u);
    EXPECT_EQ(h.backend.busRegistry().liveCount(), 1u);

    h.peer.fail_release = false;
    auto blocked        = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), error::error_t::BUSY);

    auto second = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(32).setPinSda(33));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_EQ(h.peer.last_bus_id, 1u);
}

TEST(RemoteBackend, ExplicitCloseClosesProxyRevivedFromWeakPointer)
{
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());

    std::weak_ptr<bus::IBus> weak = acquired.value();
    std::shared_ptr<bus::IBus> revived;
    h.peer.release_hook = [&]() { revived = weak.lock(); };
    auto closed         = h.hal.I2C.close(acquired.value());
    ASSERT_TRUE(closed.has_value()) << "err=" << error::toString(closed.error());
    ASSERT_TRUE(revived);

    auto stale = std::static_pointer_cast<i2c::IBus>(revived);
    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;
    auto operation = transferI2cThroughAccessor(*stale, cfg, desc, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(operation.has_value());
    EXPECT_EQ(operation.error(), error::error_t::CLOSED);
}

TEST(RemoteBackend, ExplicitCloseFailureRollsBackAndCanRetry)
{
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());

    h.peer.fail_release = true;
    auto failed         = h.hal.I2C.close(acquired.value());
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::IO_ERROR);
    ASSERT_TRUE(acquired.value());

    h.peer.fail_release = false;
    auto retried        = h.hal.I2C.close(acquired.value());
    ASSERT_TRUE(retried.has_value()) << "err=" << error::toString(retried.error());
    EXPECT_FALSE(acquired.value());
    EXPECT_EQ(h.peer.release_count, 1u);
}

TEST(RemoteBackend, NaturalReleaseInsideSessionLeaseDoesNotDeadlockAndQuarantinesId)
{
    RemoteConfigCompatHarness h;
    const i2c::LogicalBusConfig cfg = i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21);
    auto acquired = h.hal.I2C.acquire(cfg);
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    ASSERT_EQ(h.peer.last_bus_id, 0u);

    auto handle = h.session.sharedHandle();
    {
        remote::RemoteSessionHandle::Lease session_lease{*handle};
        ASSERT_TRUE(session_lease);
        acquired.value().reset();
    }
    EXPECT_EQ(h.peer.release_count, 0u);

    auto same_identity = h.hal.I2C.acquire(cfg);
    ASSERT_FALSE(same_identity.has_value());
    EXPECT_EQ(same_identity.error(), error::error_t::BUSY);
    EXPECT_EQ(h.backend.busRegistry().liveCount(), 1u);

    auto reacquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(32).setPinSda(33));
    ASSERT_TRUE(reacquired.has_value()) << "err=" << error::toString(reacquired.error());
    EXPECT_EQ(h.peer.last_bus_id, 1u);
}

TEST(RemoteBackend, NaturalReleaseKeepsIdentityTombstonedThroughPeerCallback)
{
    RemoteConfigCompatHarness h;
    const i2c::LogicalBusConfig cfg = i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21);
    auto acquired = h.hal.I2C.acquire(cfg);
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());

    error::error_t callback_error = error::error_t::OK;
    h.peer.release_hook           = [&]() {
        auto during_release = h.hal.I2C.acquire(cfg);
        ASSERT_FALSE(during_release.has_value());
        callback_error = during_release.error();
    };
    acquired.value().reset();
    EXPECT_EQ(callback_error, error::error_t::BUSY);
    EXPECT_EQ(h.peer.release_count, 1u);

    h.peer.release_hook = {};
    auto reacquired     = h.hal.I2C.acquire(cfg);
    ASSERT_TRUE(reacquired.has_value()) << "err=" << error::toString(reacquired.error());
    EXPECT_EQ(h.peer.last_bus_id, 0u);
}

TEST(RemoteSessionHandle, BorrowedHandlesShareCanonicalGate)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    auto first  = remote::makeBorrowedSessionHandle(session);
    auto second = remote::makeBorrowedSessionHandle(session);
    ASSERT_TRUE(first);
    EXPECT_EQ(first.get(), second.get());
}

TEST(RemoteTransferWire, RepeatedUartWriteOmitsUnchangedConfigure)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    uart::Bus_remote bus{session, 0, uart::IBusConfig{}};
    uart::AccessConfig cfg{};
    cfg.baud_rate            = 115200;
    uint8_t first_payload[]  = {0x11, 0x12};
    uint8_t second_payload[] = {0x21, 0x22};
    data::MemorySource first_src{first_payload, sizeof(first_payload)};
    data::MemorySource second_src{second_payload, sizeof(second_payload)};
    uart::TxAccessor accessor{bus, cfg};

    auto first = accessor.write(first_src, sizeof(first_payload));
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    auto second = accessor.write(second_src, sizeof(second_payload));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());

    ASSERT_EQ(peer.requests.size(), 3u);
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
    EXPECT_FALSE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusConfigure));
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusStreamTransfer));
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[2], bytecode::OpCode::BusStreamTransfer));
}

TEST(RemoteTransferWire, ConfigChangeResendsConfigure)
{
    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        uart::Bus_remote bus{session, 0, uart::IBusConfig{}};
        uart::AccessConfig cfg{};
        cfg.baud_rate     = 115200;
        uint8_t payload[] = {0x31};
        data::MemorySource first_src{payload, sizeof(payload)};
        data::MemorySource second_src{payload, sizeof(payload)};
        uart::TxAccessor accessor{bus, cfg};

        auto first = accessor.write(first_src, sizeof(payload));
        ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
        cfg.baud_rate = 230400;
        ASSERT_TRUE(accessor.setConfig(cfg).has_value());
        auto second = accessor.write(second_src, sizeof(payload));
        ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());

        ASSERT_EQ(peer.requests.size(), 4u);
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[2], bytecode::OpCode::BusConfigure));
    }

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        i2c::Bus_remote bus{session, 0, i2c::IBusConfig{}};
        i2c::MasterAccessConfig cfg{};
        cfg.address = 0x52;
        i2c::TransferDesc desc;

        auto first = transferI2cThroughAccessor(bus, cfg, desc, nullptr, 0, nullptr, 0);
        ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
        auto same = transferI2cThroughAccessor(bus, cfg, desc, nullptr, 0, nullptr, 0);
        ASSERT_TRUE(same.has_value()) << "err=" << error::toString(same.error());
        cfg.address  = 0x53;
        auto changed = transferI2cThroughAccessor(bus, cfg, desc, nullptr, 0, nullptr, 0);
        ASSERT_TRUE(changed.has_value()) << "err=" << error::toString(changed.error());

        ASSERT_EQ(peer.requests.size(), 5u);
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusTransfer));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[2], bytecode::OpCode::BusTransfer));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[3], bytecode::OpCode::BusConfigure));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[4], bytecode::OpCode::BusTransfer));
    }
}

TEST(RemoteTransferWire, HelloInvalidatesConfigCache)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    uart::Bus_remote bus{session, 0, uart::IBusConfig{}};
    uart::AccessConfig cfg{};
    cfg.baud_rate     = 115200;
    uint8_t payload[] = {0x41};
    data::MemorySource first_src{payload, sizeof(payload)};
    data::MemorySource second_src{payload, sizeof(payload)};
    data::MemorySource third_src{payload, sizeof(payload)};
    uart::TxAccessor accessor{bus, cfg};

    auto first = accessor.write(first_src, sizeof(payload));
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    auto second = accessor.write(second_src, sizeof(payload));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    auto hello = session.hello();
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());
    auto third = accessor.write(third_src, sizeof(payload));
    ASSERT_TRUE(third.has_value()) << "err=" << error::toString(third.error());

    ASSERT_EQ(peer.requests.size(), 4u);
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
    EXPECT_FALSE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusConfigure));
    EXPECT_FALSE(scriptContainsOpcode(peer.requests[2], bytecode::OpCode::BusConfigure));
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[3], bytecode::OpCode::BusConfigure));
}

TEST(RemoteTransferWire, ErrorResponseDoesNotUpdateConfigCache)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    uart::Bus_remote bus{session, 0, uart::IBusConfig{}};
    uart::AccessConfig cfg{};
    cfg.baud_rate            = 115200;
    uint8_t first_payload[]  = {0x51};
    uint8_t second_payload[] = {0x52};
    data::MemorySource first_src{first_payload, sizeof(first_payload)};
    data::MemorySource second_src{second_payload, sizeof(second_payload)};
    uart::TxAccessor accessor{bus, cfg};

    peer.fail_next_request = true;
    auto first             = accessor.write(first_src, sizeof(first_payload));
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), error::error_t::IO_ERROR);
    auto second = accessor.write(second_src, sizeof(second_payload));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());

    ASSERT_EQ(peer.requests.size(), 3u);
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusConfigure));
}

TEST(RemoteConfigCompat, LogicalSpiThenPortableRejectsWireOmittedDc)
{
    RemoteConfigCompatHarness h;

    auto logical = h.hal.SPI.acquire(spi::LogicalBusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19));
    ASSERT_TRUE(logical.has_value()) << "err=" << error::toString(logical.error());

    spi::IBusConfig portable;
    portable.pin_clk  = 18;
    portable.pin_mosi = 23;
    portable.pin_miso = 19;
    portable.pin_dc   = 5;

    const auto unsupported = h.hal.SPI.acquire(portable);
    ASSERT_FALSE(unsupported.has_value());
    EXPECT_EQ(unsupported.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(h.peer.create_count, 1u);

    portable.pin_dc = -1;
    auto reacquired = h.hal.SPI.acquire(portable);
    ASSERT_TRUE(reacquired.has_value()) << "err=" << error::toString(reacquired.error());
    EXPECT_EQ(logical.value().get(), reacquired.value().get());
    EXPECT_EQ(h.peer.create_count, 1u);
}

TEST(RemoteConfigCompat, LogicalUartThenPortableRejectsWireOmittedFlowControl)
{
    RemoteConfigCompatHarness h;

    auto logical = h.hal.UART.acquire(uart::LogicalBusConfig{}.setPinTx(17).setPinRx(16));
    ASSERT_TRUE(logical.has_value()) << "err=" << error::toString(logical.error());

    uart::IBusConfig portable;
    portable.pin_tx  = 17;
    portable.pin_rx  = 16;
    portable.pin_rts = 4;

    const auto unsupported = h.hal.UART.acquire(portable);
    ASSERT_FALSE(unsupported.has_value());
    EXPECT_EQ(unsupported.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(h.peer.create_count, 1u);

    portable.pin_rts = -1;
    auto reacquired = h.hal.UART.acquire(portable);
    ASSERT_TRUE(reacquired.has_value()) << "err=" << error::toString(reacquired.error());
    EXPECT_EQ(logical.value().get(), reacquired.value().get());
    EXPECT_EQ(h.peer.create_count, 1u);
}

TEST(RemoteConfigCompat, LogicalI2sThenPortableRejectsMclkAndNormalizesBuffers)
{
    RemoteConfigCompatHarness h;

    auto logical = h.hal.I2S.acquire(i2s::LogicalBusConfig{}.setPinBclk(12).setPinWs(0).setPinDout(2).setPinDin(34));
    ASSERT_TRUE(logical.has_value()) << "err=" << error::toString(logical.error());

    i2s::IBusConfig portable;
    portable.pin_bclk       = 12;
    portable.pin_ws         = 0;
    portable.pin_dout       = 2;
    portable.pin_din        = 34;
    portable.pin_mclk       = 3;
    portable.tx_buffer_size = 8000;
    portable.rx_buffer_size = 8191;

    const auto unsupported = h.hal.I2S.acquire(portable);
    ASSERT_FALSE(unsupported.has_value());
    EXPECT_EQ(unsupported.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(h.peer.create_count, 1u);

    portable.pin_mclk = -1;
    auto reacquired = h.hal.I2S.acquire(portable);
    ASSERT_TRUE(reacquired.has_value()) << "err=" << error::toString(reacquired.error());
    EXPECT_EQ(logical.value().get(), reacquired.value().get());
    EXPECT_EQ(h.peer.create_count, 1u);
}

TEST(RemoteConfigCompat, UnsupportedBusPinsAreRejectedBeforeNegotiation)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};
    unsigned polls = 0;
    session.setPeerPoll([](void* ctx) { ++*static_cast<unsigned*>(ctx); }, &polls);

    const auto spi = hal.SPI.acquire(spi::BusConfig{}.setPinClk(18).setPinD2(5));
    ASSERT_FALSE(spi.has_value());
    EXPECT_EQ(spi.error(), error::error_t::UNSUPPORTED);
    const auto uart = hal.UART.acquire(uart::BusConfig{}.setPinTx(17).setPinCts(16));
    ASSERT_FALSE(uart.has_value());
    EXPECT_EQ(uart.error(), error::error_t::UNSUPPORTED);
    const auto i2s = hal.I2S.acquire(i2s::BusConfig{}.setPinBclk(12).setPinWs(0).setPinDout(2).setPinMclk(3));
    ASSERT_FALSE(i2s.has_value());
    EXPECT_EQ(i2s.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(polls, 0u);
}

TEST(RemoteTransferWire, NonemptyStreamSuccessRequiresValidActualTotals)
{
    using remote::detail::decodeStreamTotals;
    const uint8_t totals[]{3, 0, 0, 0, 2, 0, 0, 0};
    const auto actual = decodeStreamTotals({totals, sizeof(totals)}, {4, 3}, true);
    ASSERT_TRUE(actual.has_value()) << error::toString(actual.error());
    EXPECT_EQ(actual->tx, 3u);
    EXPECT_EQ(actual->rx, 2u);
    for (const data::ConstDataSpan stored : {data::ConstDataSpan{}, data::ConstDataSpan{totals, 7}}) {
        const auto malformed = decodeStreamTotals(stored, {4, 3}, true);
        ASSERT_FALSE(malformed.has_value());
        EXPECT_EQ(malformed.error(), error::error_t::PROTOCOL_ERROR);
    }
    const auto exceeds_request = decodeStreamTotals({totals, sizeof(totals)}, {2, 3}, true);
    ASSERT_FALSE(exceeds_request.has_value());
    EXPECT_EQ(exceeds_request.error(), error::error_t::PROTOCOL_ERROR);

    const auto rejected = decodeStreamTotals({}, {4, 3}, false);
    ASSERT_TRUE(rejected.has_value()) << error::toString(rejected.error());
    const auto empty = decodeStreamTotals({}, {}, true);
    ASSERT_TRUE(empty.has_value()) << error::toString(empty.error());
}

TEST(RemoteConfigCompat, PortableI2sRejectsIncompleteStandardWiringBeforeBusCreate)
{
    RemoteConfigCompatHarness h;
    const auto expect_invalid = [&h](i2s::IBusConfig cfg) {
        auto acquired = h.hal.I2S.acquire(cfg);
        ASSERT_FALSE(acquired.has_value());
        EXPECT_EQ(acquired.error(), error::error_t::INVALID_ARGUMENT) << "err=" << error::toString(acquired.error());
        EXPECT_EQ(h.peer.create_count, 0u);
    };

    i2s::IBusConfig missing_bclk;
    missing_bclk.pin_ws   = 0;
    missing_bclk.pin_dout = 2;
    expect_invalid(missing_bclk);

    i2s::IBusConfig missing_ws;
    missing_ws.pin_bclk = 12;
    missing_ws.pin_din  = 34;
    expect_invalid(missing_ws);

    i2s::IBusConfig missing_data;
    missing_data.pin_bclk = 12;
    missing_data.pin_ws   = 0;
    expect_invalid(missing_data);
}

TEST(RemoteConfigCompat, PortableUartRejectsDifferentWireBufferUnit)
{
    RemoteConfigCompatHarness h;

    uart::IBusConfig cfg_a;
    cfg_a.pin_tx         = 25;
    cfg_a.pin_rx         = 26;
    cfg_a.rx_buffer_size = 512;

    auto first = h.hal.UART.acquire(cfg_a);
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());

    uart::IBusConfig cfg_b = cfg_a;
    cfg_b.rx_buffer_size   = 1024;

    auto second = h.hal.UART.acquire(cfg_b);
    ASSERT_FALSE(second.has_value());
    EXPECT_EQ(second.error(), error::error_t::INVALID_STATE) << "err=" << error::toString(second.error());
    EXPECT_EQ(h.peer.create_count, 1u);
}

TEST(MuxRemoteServerAdapter, DispatchesRequestToHandler)
{
    SessionPair pair;

    struct HandlerCtx {
        int calls             = 0;
        frame::Kind last_kind = frame::Kind::Padding;
        uint8_t last_seq      = 0;
        size_t last_payload   = 0;
    } handler_ctx;

    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ab.sink()};
    adapter.setExternalPoll(true);
    adapter.setHandler(
        [](void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload, data::MuxFrameEncoder& enc,
           data::MuxFrameDecoder& dec) -> result_t<void> {
            (void)dec;
            auto* h = static_cast<HandlerCtx*>(ctx);
            h->calls++;
            h->last_kind    = kind;
            h->last_seq     = seq;
            h->last_payload = payload.size;
            if (kind == frame::Kind::Request) {
                (void)enc.writeFrame(frame::Kind::Response, seq, payload);
            }
            return {};
        },
        &handler_ctx);

    const uint8_t script[] = {0x42, 0x43};
    (void)pair.enc_a.writeFrame(frame::Kind::Request, 0x07, {script, sizeof(script)});
    pair.pump();

    adapter.pumpWire();
    auto r = adapter.service();
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(r.value(), 1u);
    EXPECT_EQ(handler_ctx.calls, 1);
    EXPECT_EQ(handler_ctx.last_kind, frame::Kind::Request);
    EXPECT_EQ(handler_ctx.last_seq, 0x07);
    EXPECT_EQ(handler_ctx.last_payload, sizeof(script));
}

TEST(MuxRemoteServerAdapter, LatchesFirstHandlerErrorAndRecoversOnNextPump)
{
    SessionPair pair;

    struct HandlerCtx {
        size_t calls = 0;
        bool fail    = true;
    } handler_ctx;

    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setExternalPoll(true);
    adapter.setHandler(
        [](void* ctx, frame::Kind, uint8_t, data::ConstDataSpan, data::MuxFrameEncoder&,
           data::MuxFrameDecoder&) -> result_t<void> {
            auto* h = static_cast<HandlerCtx*>(ctx);
            ++h->calls;
            if (h->fail) {
                return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            return {};
        },
        &handler_ctx);

    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 1, {}).has_value());
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 2, {}).has_value());
    pumpValue(pair.enc_a);
    SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());

    auto failed = adapter.pumpWire();
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::OUT_OF_RESOURCE) << "err=" << error::toString(failed.error());
    EXPECT_EQ(handler_ctx.calls, 1u);

    auto count_after_error = adapter.service();
    ASSERT_TRUE(count_after_error.has_value()) << "err=" << error::toString(count_after_error.error());
    EXPECT_EQ(count_after_error.value(), 0u);

    handler_ctx.fail = false;
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 3, {}).has_value());
    pumpValue(pair.enc_a);
    SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());

    auto recovered = adapter.pumpWire();
    ASSERT_TRUE(recovered.has_value()) << "err=" << error::toString(recovered.error());
    EXPECT_EQ(handler_ctx.calls, 2u);
    auto recovered_count = adapter.service();
    ASSERT_TRUE(recovered_count.has_value()) << "err=" << error::toString(recovered_count.error());
    EXPECT_EQ(recovered_count.value(), 1u);

    adapter.setExternalPoll(false);
    handler_ctx.fail = true;
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 4, {}).has_value());
    pumpValue(pair.enc_a);
    SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());

    auto service_failed = adapter.service();
    ASSERT_FALSE(service_failed.has_value());
    EXPECT_EQ(service_failed.error(), error::error_t::OUT_OF_RESOURCE)
        << "err=" << error::toString(service_failed.error());
    EXPECT_EQ(handler_ctx.calls, 3u);

    handler_ctx.fail = false;
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 5, {}).has_value());
    pumpValue(pair.enc_a);
    SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());

    auto service_recovered = adapter.service();
    ASSERT_TRUE(service_recovered.has_value()) << "err=" << error::toString(service_recovered.error());
    EXPECT_EQ(service_recovered.value(), 1u);
    EXPECT_EQ(handler_ctx.calls, 4u);
}

TEST(RemoteServerHandler, GpioPollReadsSubscribedPortOnceAndEmitsPinEvents)
{
    PortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    const types::gpio_number_t pins[] = {types::makeGpioNumber(0, 1), types::makeGpioNumber(0, 3)};
    auto sub                          = remote::RemoteServerHandler::gpioSubscribe(&handler, true, pins, 2);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());
    for (const auto pin : pins) {
        auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
        ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());
    }

    device.port.read_pin_calls  = 0;
    device.port.read_port_calls = 0;
    device.port.value           = (1u << 1) | (1u << 3);

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));

    std::vector<uint8_t> event_body;
    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind != frame::Kind::Event) {
                return;
            }
            auto* body = static_cast<std::vector<uint8_t>*>(ctx);
            body->assign(view.payload.data, view.payload.data + view.payload.size);
        },
        &event_body);

    auto poll = remote::RemoteServerHandler::poll(&handler, enc);
    ASSERT_TRUE(poll.has_value()) << "err=" << error::toString(poll.error());
    EXPECT_EQ(device.port.read_port_calls, 1u);
    EXPECT_EQ(device.port.read_pin_calls, 0u);

    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());
    ASSERT_FALSE(event_body.empty());

    bytecode::BytecodeRunner runner{alloc};
    runner.setReceiveOnly(true);
    GpioEventCapture capture;
    runner.setGpioEventHandler(&GpioEventCapture::onEvent, &capture);
    auto run = runner.runEvent({event_body.data(), event_body.size()});
    ASSERT_TRUE(run.has_value()) << "err=" << error::toString(run.error());

    ASSERT_EQ(capture.events.size(), 2u);
    EXPECT_EQ(capture.events[0].pin, pins[0]);
    EXPECT_TRUE(capture.events[0].level);
    EXPECT_EQ(capture.events[1].pin, pins[1]);
    EXPECT_TRUE(capture.events[1].level);
}

TEST(RemoteServerHandler, GpioPollDoesNotConsumeEventSequenceWhenQueueIsFull)
{
    PortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    const auto pin = types::makeGpioNumber(0, 1);
    ASSERT_TRUE(remote::RemoteServerHandler::gpioSubscribe(&handler, true, &pin, 1).has_value());
    ASSERT_TRUE(remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input).has_value());
    device.port.value = 1u << 1;

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    for (size_t i = 0; i < data::BlockSource::kMaxBlocks; ++i) {
        ASSERT_TRUE(enc.writeDelimiter().has_value());
    }

    auto full = remote::RemoteServerHandler::poll(&handler, enc);
    ASSERT_FALSE(full.has_value());
    EXPECT_EQ(full.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(handler.gpio_event_seq, 0u);
    enc.releaseAll();

    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));
    data::MuxFrameDecoder dec{alloc};
    uint8_t event_seq = 0xFF;
    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind == frame::Kind::Event) {
                *static_cast<uint8_t*>(ctx) = view.b3;
            }
        },
        &event_seq);

    auto retried = remote::RemoteServerHandler::poll(&handler, enc);
    ASSERT_TRUE(retried.has_value()) << "err=" << error::toString(retried.error());
    EXPECT_EQ(handler.gpio_event_seq, 1u);
    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());
    EXPECT_EQ(event_seq, 0u);
}

TEST(RemoteServerHandler, GpioSubscriptionUsesIGPIOPortOrdinal)
{
    ReorderedPortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    const auto pin = types::makeGpioNumber(0, 0);  // local 0 belongs to port ordinal 1
    auto sub       = remote::RemoteServerHandler::gpioSubscribe(&handler, true, &pin, 1);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());
    auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
    ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());

    device.ports[0].read_port_calls = 0;
    device.ports[1].read_port_calls = 0;
    device.ports[1].value           = 1u;

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));
    std::vector<uint8_t> event_body;
    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind == frame::Kind::Event) {
                auto* body = static_cast<std::vector<uint8_t>*>(ctx);
                body->assign(view.payload.data, view.payload.data + view.payload.size);
            }
        },
        &event_body);

    auto poll = remote::RemoteServerHandler::poll(&handler, enc);
    ASSERT_TRUE(poll.has_value()) << "err=" << error::toString(poll.error());
    EXPECT_EQ(device.ports[0].read_port_calls, 0u);
    EXPECT_EQ(device.ports[1].read_port_calls, 1u);

    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());
    ASSERT_FALSE(event_body.empty());

    bytecode::BytecodeRunner runner{alloc};
    runner.setReceiveOnly(true);
    GpioEventCapture capture;
    runner.setGpioEventHandler(&GpioEventCapture::onEvent, &capture);
    auto run = runner.runEvent({event_body.data(), event_body.size()});
    ASSERT_TRUE(run.has_value()) << "err=" << error::toString(run.error());
    ASSERT_EQ(capture.events.size(), 1u);
    EXPECT_EQ(capture.events[0].pin, pin);
    EXPECT_TRUE(capture.events[0].level);
}

TEST(RemoteServerHandler, GpioPollHandlesSubscribedPortOnePins)
{
    TwoPortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    const types::gpio_number_t pins[] = {types::makeGpioNumber(0, 32), types::makeGpioNumber(0, 33)};
    auto sub                          = remote::RemoteServerHandler::gpioSubscribe(&handler, true, pins, 2);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());
    for (const auto pin : pins) {
        auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
        ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());
    }

    device.ports[0].read_port_calls = 0;
    device.ports[1].read_port_calls = 0;
    device.ports[1].read_pin_calls  = 0;
    device.ports[1].value           = (1u << 0) | (1u << 1);

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));

    std::vector<uint8_t> event_body;
    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind != frame::Kind::Event) {
                return;
            }
            auto* body = static_cast<std::vector<uint8_t>*>(ctx);
            body->assign(view.payload.data, view.payload.data + view.payload.size);
        },
        &event_body);

    auto poll = remote::RemoteServerHandler::poll(&handler, enc);
    ASSERT_TRUE(poll.has_value()) << "err=" << error::toString(poll.error());
    EXPECT_EQ(device.ports[0].read_port_calls, 0u);
    EXPECT_EQ(device.ports[1].read_port_calls, 1u);
    EXPECT_EQ(device.ports[1].read_pin_calls, 0u);

    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());
    ASSERT_FALSE(event_body.empty());

    bytecode::BytecodeRunner runner{alloc};
    runner.setReceiveOnly(true);
    GpioEventCapture capture;
    runner.setGpioEventHandler(&GpioEventCapture::onEvent, &capture);
    auto run = runner.runEvent({event_body.data(), event_body.size()});
    ASSERT_TRUE(run.has_value()) << "err=" << error::toString(run.error());

    ASSERT_EQ(capture.events.size(), 2u);
    EXPECT_EQ(capture.events[0].pin, pins[0]);
    EXPECT_TRUE(capture.events[0].level);
    EXPECT_EQ(capture.events[1].pin, pins[1]);
    EXPECT_TRUE(capture.events[1].level);
}

TEST(RemoteServerHandler, GpioChangeEventsRequireModeOptInAndHelloResetsMask)
{
    PortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    const auto pin = types::makeGpioNumber(0, 2);
    auto sub       = remote::RemoteServerHandler::gpioSubscribe(&handler, true, &pin, 1);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());

    std::vector<uint8_t> event_body;
    device.port.value = 1u << 2;
    auto masked_poll  = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(masked_poll.has_value()) << "err=" << error::toString(masked_poll.error());
    EXPECT_TRUE(event_body.empty());

    auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
    ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());
    device.port.value = 0;
    auto opt_in_poll  = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(opt_in_poll.has_value()) << "err=" << error::toString(opt_in_poll.error());
    ASSERT_FALSE(event_body.empty());

    GpioEventCapture capture;
    auto decoded = decodeGpioEventBody(event_body, capture);
    ASSERT_TRUE(decoded.has_value()) << "err=" << error::toString(decoded.error());
    ASSERT_EQ(capture.events.size(), 1u);
    EXPECT_EQ(capture.events[0].pin, pin);
    EXPECT_FALSE(capture.events[0].level);

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    auto hello = remote::RemoteServerHandler::handler(&handler, frame::Kind::HelloReq, 1, {}, enc, dec);
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());

    sub = remote::RemoteServerHandler::gpioSubscribe(&handler, true, &pin, 1);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());
    device.port.value = 1u << 2;
    auto after_hello  = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(after_hello.has_value()) << "err=" << error::toString(after_hello.error());
    EXPECT_TRUE(event_body.empty());
}

TEST(RemoteServerHandler, GpioPinsClaimedClearsModeOptInUntilModeIsSetAgain)
{
    PortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    remote::ServerBusPool pool;
    pool.pins_claimed_fn  = &remote::RemoteServerHandler::gpioPinsClaimed;
    pool.pins_claimed_ctx = &handler;

    const auto pin = types::makeGpioNumber(0, 2);
    auto sub       = remote::RemoteServerHandler::gpioSubscribe(&handler, true, &pin, 1);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());

    auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
    ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());
    device.port.value = 1u << 2;

    std::vector<uint8_t> event_body;
    auto opt_in_poll = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(opt_in_poll.has_value()) << "err=" << error::toString(opt_in_poll.error());
    ASSERT_FALSE(event_body.empty());

    GpioEventCapture capture;
    auto decoded = decodeGpioEventBody(event_body, capture);
    ASSERT_TRUE(decoded.has_value()) << "err=" << error::toString(decoded.error());
    ASSERT_EQ(capture.events.size(), 1u);
    EXPECT_EQ(capture.events[0].pin, pin);
    EXPECT_TRUE(capture.events[0].level);

    ASSERT_NE(pool.pins_claimed_fn, nullptr);
    const types::gpio_number_t claimed[] = {pin};
    pool.pins_claimed_fn(pool.pins_claimed_ctx, claimed, 1);

    device.port.value = 0;
    auto claimed_poll = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(claimed_poll.has_value()) << "err=" << error::toString(claimed_poll.error());
    EXPECT_TRUE(event_body.empty());

    mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
    ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());
    device.port.value  = 1u << 2;
    auto reopt_in_poll = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(reopt_in_poll.has_value()) << "err=" << error::toString(reopt_in_poll.error());
    ASSERT_FALSE(event_body.empty());

    GpioEventCapture reopt_capture;
    decoded = decodeGpioEventBody(event_body, reopt_capture);
    ASSERT_TRUE(decoded.has_value()) << "err=" << error::toString(decoded.error());
    ASSERT_EQ(reopt_capture.events.size(), 1u);
    EXPECT_EQ(reopt_capture.events[0].pin, pin);
    EXPECT_TRUE(reopt_capture.events[0].level);
}

TEST(RemoteServerHandler, GpioSubscribeRequestEmitsInitialSnapshotEvent)
{
    TwoPortMaskGPIO device;
    device.ports[1].value = 1u << 0;
    gpio::GPIOGroup group{&device};

    uint8_t server_scratch[remote::kMaxScriptSize];
    remote::Server srv{data::DataSpan{server_scratch, sizeof(server_scratch)}};
    srv.setGPIOGroup(group);

    remote::RemoteServerHandler handler;
    handler.server     = &srv;
    handler.gpio_group = &group;
    srv.runner().setGpioSubscribeHandler(&remote::RemoteServerHandler::gpioSubscribe, &handler);
    srv.runner().setGpioModeHandler(&remote::RemoteServerHandler::gpioModeSet, &handler);

    const types::gpio_number_t pins[] = {types::makeGpioNumber(0, 32), types::makeGpioNumber(0, 33)};
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder script_enc{script};
    auto enc_sub = script_enc.gpioSubscribe(pins, 2);
    ASSERT_TRUE(enc_sub.has_value());
    auto enc_end = script_enc.end();
    ASSERT_TRUE(enc_end.has_value());

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));

    struct Capture {
        std::vector<frame::Kind> kinds;
        std::vector<uint8_t> event_body;
        size_t response_count = 0;
    } capture_frames;

    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* cap = static_cast<Capture*>(ctx);
            cap->kinds.push_back(view.kind);
            if (view.kind == frame::Kind::Event) {
                cap->event_body.assign(view.payload.data, view.payload.data + view.payload.size);
            } else if (view.kind == frame::Kind::Response) {
                ++cap->response_count;
            }
        },
        &capture_frames);

    auto handled = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 7,
                                                        {script_buf, script.written()}, enc, dec);
    ASSERT_TRUE(handled.has_value());

    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());

    ASSERT_GE(capture_frames.kinds.size(), 2u);
    EXPECT_EQ(capture_frames.kinds[0], frame::Kind::Event);
    EXPECT_EQ(capture_frames.kinds[1], frame::Kind::Response);
    EXPECT_EQ(capture_frames.response_count, 1u);
    ASSERT_FALSE(capture_frames.event_body.empty());

    bytecode::BytecodeRunner runner{alloc};
    runner.setReceiveOnly(true);
    GpioEventCapture capture;
    runner.setGpioEventHandler(&GpioEventCapture::onEvent, &capture);
    auto run = runner.runEvent({capture_frames.event_body.data(), capture_frames.event_body.size()});
    ASSERT_TRUE(run.has_value());

    ASSERT_EQ(capture.events.size(), 2u);
    EXPECT_EQ(capture.events[0].pin, pins[0]);
    EXPECT_TRUE(capture.events[0].level);
    EXPECT_EQ(capture.events[1].pin, pins[1]);
    EXPECT_FALSE(capture.events[1].level);
}

TEST(RemoteServerHandler, GpioSnapshotYieldsLastEncoderSlotToResponse)
{
    TwoPortMaskGPIO device;
    device.ports[1].value = 1u << 0;
    gpio::GPIOGroup group{&device};

    uint8_t server_scratch[remote::kMaxScriptSize];
    remote::Server srv{data::DataSpan{server_scratch, sizeof(server_scratch)}};
    srv.setGPIOGroup(group);

    remote::RemoteServerHandler handler;
    handler.server     = &srv;
    handler.gpio_group = &group;
    srv.runner().setGpioSubscribeHandler(&remote::RemoteServerHandler::gpioSubscribe, &handler);

    const types::gpio_number_t pin = types::makeGpioNumber(0, 32);
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder script_enc{script};
    auto encoded = script_enc.gpioSubscribe(&pin, 1);
    if (encoded.has_value()) {
        encoded = script_enc.end();
    }
    ASSERT_TRUE(encoded.has_value()) << "err=" << error::toString(encoded.error());

    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    for (size_t i = 0; i + 1 < data::BlockSource::kMaxBlocks; ++i) {
        ASSERT_TRUE(pair.enc_b.writeFrame(frame::Kind::Ping, static_cast<uint8_t>(i), {}).has_value());
    }
    ASSERT_EQ(pair.enc_b.output().blockCount(), data::BlockSource::kMaxBlocks - 1);

    auto handled = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 7,
                                                        {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    EXPECT_EQ(pair.enc_b.output().blockCount(), data::BlockSource::kMaxBlocks);

    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    size_t event_count    = 0;
    size_t response_count = 0;
    for (const auto& captured : capture.frames) {
        event_count += captured.kind == frame::Kind::Event ? 1u : 0u;
        response_count += captured.kind == frame::Kind::Response && captured.seq == 7 ? 1u : 0u;
    }
    EXPECT_EQ(event_count, 0u);
    EXPECT_EQ(response_count, 1u);
}

TEST(RemoteServerStreamTransfer, I2SWriteReachesRegisteredBusAndCompletes)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = m5::hal::v2::bus::WaitFor::ms(100);
    RecordingI2SBus bus{37};
    i2s::TxAccessor tx{bus, cfg};
    auto reg = server.registerI2S(0, tx);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    std::array<uint8_t, 513> payload{};
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>((i * 13u + 7u) & 0xFFu);
    }
    data::MemorySource src{payload.data(), payload.size()};
    const uint8_t stream_id = session.attachStream(&src, nullptr);
    ASSERT_NE(stream_id, 0xFF);

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e = enc.i2sConfig(0, cfg);
    if (e.has_value()) {
        e = enc.busWait(types::bus_kind_t::I2S, 0, bus::WaitFor::ms(1000));
        if (e.has_value())
            e = enc.streamTransfer(types::bus_kind_t::I2S, 0, stream_id, static_cast<uint32_t>(payload.size()), 0, {});
    }
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto req = session.request({script_buf, script.written()});
    session.detachStream(stream_id);
    ASSERT_TRUE(req.has_value()) << "err=" << error::toString(req.error());
    auto chk = session.checkResponse();
    ASSERT_TRUE(chk.has_value()) << "err=" << error::toString(chk.error());

    EXPECT_GT(bus.write_calls, 1u);
    ASSERT_EQ(bus.bytes.size(), payload.size());
    EXPECT_EQ(0, ::memcmp(bus.bytes.data(), payload.data(), payload.size()));
    EXPECT_TRUE(src.eof());
}

TEST(RemoteTransferWire, OverlongSourceIsCappedAtRequestedTxLen)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = m5::hal::v2::bus::WaitFor::ms(100);
    RecordingI2SBus device_bus{64};
    i2s::TxAccessor tx{device_bus, cfg};
    auto reg = server.registerI2S(0, tx);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    std::array<uint8_t, 20> payload{};
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>(i + 1);
    }
    data::MemorySource src{payload.data(), payload.size()};
    i2s::Bus_remote host_bus{session, 0};
    i2s::TxAccessor host_tx{host_bus, cfg};

    auto written = host_tx.write(src, 8);
    ASSERT_TRUE(written.has_value()) << "err=" << error::toString(written.error());
    EXPECT_EQ(written.value(), 8u);

    ASSERT_EQ(device_bus.bytes.size(), 8u);
    EXPECT_EQ(0, ::memcmp(device_bus.bytes.data(), payload.data(), 8));
    EXPECT_FALSE(src.eof());
    auto rest = src.peek(payload.size());
    ASSERT_TRUE(rest.has_value()) << "err=" << error::toString(rest.error());
    ASSERT_EQ(rest.value().size, payload.size() - 8);
    EXPECT_EQ(rest.value().data[0], payload[8]);
}

TEST(RemoteTransferWire, I2SShortReadsReturnAfterOnePhysicalRead)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    i2s::AccessConfig cfg{};
    cfg.lock_wait = bus::WaitFor::ms(0);
    cfg.read_timeout = bus::WaitFor::ms(0);
    RecordingI2SBus device_bus{64};
    i2s::RxAccessor device_rx{device_bus, cfg};
    auto registered = server.registerI2S(0, device_rx);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());

    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll([](void* ctx) { (void)static_cast<remote::RemoteServerAdapter*>(ctx)->service(); }, &adapter);

    i2s::Bus_remote host_bus{session, 0};
    i2s::RxAccessor host_rx{host_bus, cfg};
    uint8_t bytes[8] = {};
    device_bus.read_available = 2;
    auto partial = host_rx.read(bytes, sizeof(bytes));
    ASSERT_TRUE(partial.has_value()) << error::toString(partial.error());
    EXPECT_EQ(*partial, 2u);
    EXPECT_EQ(device_bus.read_calls, 1u);
    EXPECT_EQ(bytes[1], 0x39);

    device_bus.read_available = 0;
    auto empty = host_rx.read(bytes, sizeof(bytes));
    ASSERT_TRUE(empty.has_value()) << error::toString(empty.error());
    EXPECT_EQ(*empty, 0u);
    EXPECT_EQ(device_bus.read_calls, 2u);
}

TEST(RemoteTransferWire, UARTHostTransferRoundtripThroughServer)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    uart::AccessConfig cfg{};
    cfg.baud_rate          = 921600;
    cfg.first_byte_timeout = m5::hal::v2::bus::WaitFor::ms(100);
    cfg.inter_byte_timeout = m5::hal::v2::bus::WaitFor::ms(20);
    cfg.write_timeout      = m5::hal::v2::bus::WaitFor::ms(100);
    EchoUARTBus device_bus;
    uart::Accessor acc{device_bus, cfg};
    auto reg = server.registerUART(0, acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    uint8_t tx[]           = {0xE1, 0xE2, 0xE3, 0xE4, 0xE5};
    uint8_t rx[sizeof(tx)] = {};
    data::MemorySource src{tx, sizeof(tx)};
    data::MemorySink dst{rx, sizeof(rx)};
    uart::Bus_remote host_bus{session, 0, uart::IBusConfig{}};
    uart::Accessor host_accessor{host_bus, cfg};

    auto result = host_accessor.transfer(src, sizeof(tx), dst, sizeof(rx));
    ASSERT_TRUE(result.has_value()) << "err=" << error::toString(result.error());
    EXPECT_EQ(result->tx, sizeof(tx));
    EXPECT_EQ(result->rx, sizeof(rx));
    EXPECT_TRUE(src.eof());
    EXPECT_EQ(0, ::memcmp(rx, tx, sizeof(tx)));
    EXPECT_EQ(device_bus.last_cfg.baud_rate, 921600u);

    device_bus.max_write_per_call = 2;
    device_bus.timeout_after_writes = device_bus.write_calls + 1;
    data::MemorySource partial_source{tx, sizeof(tx)};
    auto partial = host_accessor.write(partial_source, sizeof(tx));
    ASSERT_TRUE(partial.has_value()) << error::toString(partial.error());
    EXPECT_EQ(*partial, 2u);
    auto remaining = partial_source.peek(sizeof(tx));
    ASSERT_TRUE(remaining.has_value()) << error::toString(remaining.error());
    ASSERT_EQ(remaining->size, sizeof(tx) - 2u);
    EXPECT_EQ(remaining->data[0], tx[2]);

    auto empty = host_accessor.write(partial_source, remaining->size);
    ASSERT_FALSE(empty.has_value());
    EXPECT_EQ(empty.error(), error::error_t::TIMEOUT_ERROR);
    device_bus.timeout_after_writes = SIZE_MAX;
    device_bus.max_write_per_call = SIZE_MAX;
    auto rest = host_accessor.write(partial_source, remaining->size);
    ASSERT_TRUE(rest.has_value()) << error::toString(rest.error());
    EXPECT_EQ(*rest, sizeof(tx) - 2u);
    EXPECT_TRUE(partial_source.eof());

    device_bus.tx_end_error = error::error_t::TIMEOUT_ERROR;
    auto one_shot = host_accessor.write(data::ConstDataSpan{tx, sizeof(tx)});
    ASSERT_TRUE(one_shot.has_value()) << error::toString(one_shot.error());
    EXPECT_EQ(*one_shot, sizeof(tx));
    bus::ScopedAccess scope{host_accessor.tx(), bus::WaitFor::ms(0)};
    ASSERT_TRUE(scope.has_value()) << m5::hal::v2::error::toString(scope.error());
    auto written = host_accessor.write(data::ConstDataSpan{tx, sizeof(tx)});
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    auto ended = scope.finish();
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(ended.error(), error::error_t::TIMEOUT_ERROR);
    device_bus.tx_end_error = error::error_t::OK;
    auto resumed = host_accessor.write(data::ConstDataSpan{tx, sizeof(tx)});
    ASSERT_TRUE(resumed.has_value()) << error::toString(resumed.error());
    EXPECT_EQ(*resumed, sizeof(tx));
}

TEST(RemoteTransferWire, UARTReadTimeoutReturnsActualShortLengthThroughServer)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    uart::AccessConfig cfg{};
    cfg.first_byte_timeout = m5::hal::v2::bus::WaitFor::ms(30);
    cfg.inter_byte_timeout = m5::hal::v2::bus::WaitFor::ms(5);
    EchoUARTBus device_bus;
    device_bus.rx_queue = {0x31, 0x32, 0x33};
    uart::Accessor device_acc{device_bus, cfg};
    ASSERT_TRUE(server.registerUART(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    uart::Bus_remote host_bus{session, 0, uart::IBusConfig{}};
    uart::RxAccessor host_rx{host_bus, cfg};
    uint8_t rx[8] = {};
    data::MemorySink dst{rx, sizeof(rx)};
    auto read = host_rx.read(dst, sizeof(rx));

    ASSERT_TRUE(read.has_value()) << "err=" << error::toString(read.error());
    EXPECT_EQ(read.value(), 3u);
    EXPECT_EQ(dst.written(), 3u);
    EXPECT_EQ(device_bus.read_calls, 1u);
    EXPECT_EQ(rx[0], 0x31);
    EXPECT_EQ(rx[1], 0x32);
    EXPECT_EQ(rx[2], 0x33);
}

TEST(RemoteTransferWire, UARTLargeReadUsesInterByteTimeoutForContinuationChunk)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    uart::AccessConfig cfg{};
    cfg.first_byte_timeout = m5::hal::v2::bus::WaitFor::ms(100);
    cfg.inter_byte_timeout = m5::hal::v2::bus::WaitFor::ms(20);
    EchoUARTBus device_bus;
    device_bus.rx_queue.resize(frame::kMaxDataPayload + 8, 0x5A);
    uart::Accessor device_acc{device_bus, cfg};
    ASSERT_TRUE(server.registerUART(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    uart::Bus_remote host_bus{session, 0, uart::IBusConfig{}};
    uart::RxAccessor host_rx{host_bus, cfg};
    std::array<uint8_t, frame::kMaxDataPayload + 32> rx{};
    data::MemorySink dst{rx.data(), rx.size()};
    auto read = host_rx.read(dst, rx.size());

    ASSERT_TRUE(read.has_value()) << "err=" << error::toString(read.error());
    EXPECT_EQ(read.value(), frame::kMaxDataPayload + 8);
    ASSERT_EQ(device_bus.read_first_timeouts.size(), 2u);
    EXPECT_EQ(device_bus.read_first_timeouts[0], bus::detail::waitMilliseconds(cfg.first_byte_timeout));
    EXPECT_EQ(device_bus.read_first_timeouts[1], bus::detail::waitMilliseconds(cfg.inter_byte_timeout));
    EXPECT_EQ(device_acc.rx().getConfig().first_byte_timeout, cfg.first_byte_timeout);
}

TEST(RemoteUARTTimeout, ResponseDeadlineIncludesConfiguredNominalTimeouts)
{
    EXPECT_EQ(remote::detail::remoteUartWriteResponseTimeoutMs(100, 5), 750u);
    EXPECT_EQ(remote::detail::remoteUartReadResponseTimeoutMs(100, 20, 5), 430u);
    EXPECT_EQ(remote::detail::remoteUartTransferResponseTimeoutMs(100, 100, 20, 5, 5), 930u);
    EXPECT_EQ(remote::detail::remoteUartTransferResponseTimeoutMs(100, 100, 20, 0, 5), 430u);
}

TEST(RemoteBusTimeout, ResponseDeadlineDerivesFromAccessConfig)
{
    // I2C: ceil(10 bytes * 9 bits / 100 kHz) = 1 ms wire + 1000 ms stall
    // allowance + 250 ms margin.
    auto interval = remote::detail::remoteIntervalResponseTimeoutMs(bus::WaitFor::ms(1000), 5000);
    ASSERT_TRUE(interval.has_value()) << error::toString(interval.error());
    EXPECT_EQ(*interval, 1250u);
    auto capped = remote::detail::remoteIntervalResponseTimeoutMs(bus::WaitForever{}, 1000);
    ASSERT_TRUE(capped.has_value()) << error::toString(capped.error());
    EXPECT_EQ(*capped, 1250u);
    // SPI payload only: ceil(1000 bytes * 8 bits * 1000 / 1 MHz) = 8 ms wire
    // + 250 ms margin.
    EXPECT_EQ(remote::detail::remoteSpiResponseTimeoutMs(1000000, 500, 500, 0, 0, 0), 258u);
    // Descriptor phases are also on the wire: 1 payload byte + 4 command
    // bytes + 4 address bytes + 255 dummy clocks = 327 clocks at 1 kHz.
    EXPECT_EQ(remote::detail::remoteSpiResponseTimeoutMs(1000, 1, 0, 4, 4, 255), 577u);
    // Payload and phase clocks share one ceil operation.
    EXPECT_EQ(remote::detail::remoteSpiResponseTimeoutMs(1000000, 1000, 0, 2, 3, 7), 259u);
    // Independent lengths must saturate instead of wrapping their size_t sum.
    EXPECT_EQ(remote::detail::remoteSpiResponseTimeoutMs(1, SIZE_MAX, SIZE_MAX, UINT8_MAX, UINT8_MAX, UINT8_MAX),
              types::TIMEOUT_FOREVER - 1);
    EXPECT_EQ(remote::detail::remoteWireBitDurationMs(UINT32_MAX - 1u, 1000), UINT32_MAX - 1u);
    EXPECT_EQ(remote::detail::remoteWireBitDurationMs(UINT32_MAX, 1000), UINT32_MAX);
    // PCM: 3200 bytes of 16-bit mono @ 16 kHz = 1600 frames = 100 ms.
    EXPECT_EQ(remote::detail::remotePcmDurationMs(16000, 16, 1, 3200), 100u);
    // 16-bit stereo @ 44.1 kHz: 4-byte frames.
    EXPECT_EQ(remote::detail::remotePcmDurationMs(44100, 16, 2, 4410 * 4), 100u);
    EXPECT_EQ(remote::detail::remotePcmResponseTimeoutMs(16000, 16, 1, 1000, 3200), 1350u);
    // Saturation must clamp below the TIMEOUT_FOREVER sentinel.
    EXPECT_EQ(remote::detail::remotePcmResponseTimeoutMs(16000, 16, 1, UINT32_MAX, 0), types::TIMEOUT_FOREVER - 1);
}

TEST(RemoteAtomicTransfer, OversizeI2CReadIsRejectedBeforeWireActivity)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PatternI2CBus device_bus{0x42, frame::kMaxDataPayload};
    i2c::MasterAccessConfig device_cfg{};
    i2c::MasterAccessor device_acc{device_bus, device_cfg};
    auto reg = server.registerI2C(0, device_acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());
    attachRealServer(session, adapter, handler, server);

    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote host_bus{session, 0, bus_cfg};
    i2c::MasterAccessConfig cfg{};
    cfg.address     = 0x42;
    cfg.stall_limit = ::m5::hal::v2::bus::WaitFor::ms(100);
    i2c::MasterAccessor host_acc{host_bus, cfg};

    std::array<uint8_t, remote::kMaxTransferRx + 1> rx{};
    data::MemorySink dst{rx.data(), rx.size()};

    auto read = host_acc.read(dst, rx.size());
    ASSERT_FALSE(m5hal_test_support::resultCompleted(read));
    EXPECT_EQ(m5hal_test_support::resultOperation(read), error::error_t::UNSUPPORTED);
    EXPECT_EQ(dst.written(), 0u);
    EXPECT_EQ(device_bus.transfer_calls, 0u);
}

TEST(RemoteAtomicTransfer, FragmentedHostSourceStillProducesOneI2CTransaction)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PatternI2CBus device_bus{0x42, remote::kMaxTransferRx};
    i2c::MasterAccessor device_acc{device_bus, i2c::MasterAccessConfig{}};
    ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x42;
    i2c::TransferDesc desc;
    desc.prefix_len = 2;
    desc.prefix[0]  = 0x12;
    desc.prefix[1]  = 0x34;
    std::array<uint8_t, 200> tx{};
    for (size_t i = 0; i < tx.size(); ++i) {
        tx[i] = static_cast<uint8_t>(i);
    }
    FragmentedMemorySource src{{tx.data(), tx.size()}, 17};

    auto transferred = transferI2cThroughAccessor(host_bus, cfg, desc, &src, tx.size(), nullptr, 0);
    ASSERT_TRUE(transferred.has_value()) << "err=" << error::toString(transferred.error());
    EXPECT_TRUE(src.eof());
    EXPECT_EQ(device_bus.transfer_calls, 1u);
    EXPECT_EQ(device_bus.tx_bytes, std::vector<uint8_t>(tx.begin(), tx.end()));
}

TEST(RemoteServer, RejectsUnconfiguredButAcceptsIntervalsAboveServerCap)
{
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    i2c::IBus backend;
    remote::I2CSlot slot;
    EXPECT_FALSE(slot.acc_cfg.configured());
    i2c::MasterAccessor unset{backend, slot.acc_cfg};
    auto rejected = server.registerI2C(0, unset);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_STATE);
    i2c::MasterAccessConfig cfg{};
    cfg.stall_limit = bus::WaitFor::ms(17);
    i2c::MasterAccessor infinite{backend, cfg};
    auto infinite_registered = server.registerI2C(0, infinite);
    ASSERT_TRUE(infinite_registered.has_value()) << error::toString(infinite_registered.error());
    cfg.lock_wait = bus::WaitFor::ms(1001);
    i2c::MasterAccessor over{backend, cfg};
    auto over_registered = server.registerI2C(1, over);
    ASSERT_TRUE(over_registered.has_value()) << error::toString(over_registered.error());
    cfg.lock_wait = bus::WaitFor::ms(123);
    i2c::MasterAccessor allowed{backend, cfg};
    auto registered = server.registerI2C(2, allowed);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    EXPECT_EQ(allowed.getConfig().lock_wait.microseconds(), 123000u);
}

TEST(RemoteServer, ManualUartChecksRxWriteTimeoutUsedByCoalescedFlush)
{
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    uart::IBus backend;
    uart::Accessor acc{backend, uart::AccessConfig{}};
    auto rx_cfg          = acc.rx().getConfig();
    rx_cfg.write_timeout = m5::hal::v2::bus::WaitFor::ms(1001);
    auto changed         = acc.rx().setConfig(rx_cfg);
    ASSERT_TRUE(changed.has_value()) << error::toString(changed.error());
    auto rejected = server.registerUART(0, acc);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
    rx_cfg.write_timeout = m5::hal::v2::bus::WaitFor::ms(1000);
    changed              = acc.rx().setConfig(rx_cfg);
    ASSERT_TRUE(changed.has_value()) << error::toString(changed.error());
    auto accepted = server.registerUART(0, acc);
    ASSERT_TRUE(accepted.has_value()) << error::toString(accepted.error());
}

TEST(RemoteServer, AllManualKindsAcceptTheirAcquisitionWait)
{
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    spi::IBus spi_bus;
    uart::IBus uart_bus;
    i2s::IBus i2s_bus;
    pdm::IBus pdm_bus;
    spi::MasterAccessor unset_spi;
    uart::Accessor unset_uart;
    i2s::Accessor unset_i2s;
    pdm::RxAccessor unset_pdm;
    EXPECT_EQ(server.registerSPI(0, unset_spi).error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(server.registerUART(0, unset_uart).error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(server.registerI2S(0, unset_i2s).error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(server.registerPDM(0, unset_pdm).error(), error::error_t::INVALID_STATE);
    uint8_t id = 0;
    for (bus::Wait wait : {bus::Wait{bus::WaitForever{}}, bus::Wait{bus::WaitFor::ms(1001)}}) {
        spi::MasterAccessConfig spi_cfg;
        uart::AccessConfig uart_cfg;
        i2s::AccessConfig i2s_cfg;
        pdm::AccessConfig pdm_cfg;
        spi_cfg.lock_wait = wait;
        uart_cfg.lock_wait = wait;
        i2s_cfg.lock_wait = wait;
        pdm_cfg.lock_wait = wait;
        spi::MasterAccessor spi_acc{spi_bus, spi_cfg};
        uart::Accessor uart_acc{uart_bus, uart_cfg};
        i2s::Accessor i2s_acc{i2s_bus, i2s_cfg};
        pdm::RxAccessor pdm_acc{pdm_bus, pdm_cfg};
        // Keep independent policy cases separate from the runner's eight-slot capacity.
        uint8_t branch_scratch[remote::kMaxScriptSize];
        remote::Server branch_server{{branch_scratch, sizeof(branch_scratch)}};
        auto spi_registered = branch_server.registerSPI(id, spi_acc);
        ASSERT_TRUE(spi_registered.has_value()) << error::toString(spi_registered.error());
        auto uart_registered = branch_server.registerUART(id, uart_acc);
        ASSERT_TRUE(uart_registered.has_value()) << error::toString(uart_registered.error());
        auto i2s_registered = branch_server.registerI2S(id, i2s_acc);
        ASSERT_TRUE(i2s_registered.has_value()) << error::toString(i2s_registered.error());
        auto pdm_registered = branch_server.registerPDM(id, pdm_acc);
        ASSERT_TRUE(pdm_registered.has_value()) << error::toString(pdm_registered.error());
        ++id;
    }
    uart::Accessor uart_acc{uart_bus, uart::AccessConfig{}};
    i2s::Accessor i2s_acc{i2s_bus, i2s::AccessConfig{}};
    uart::AccessConfig uart_cfg;
    uart_cfg.lock_wait = bus::WaitFor::ms(456);
    i2s::AccessConfig i2s_cfg;
    i2s_cfg.lock_wait = bus::WaitFor::ms(456);
    ASSERT_TRUE(uart_acc.rx().setConfig(uart_cfg).has_value());
    ASSERT_TRUE(i2s_acc.rx().setConfig(i2s_cfg).has_value());
    EXPECT_TRUE(server.registerUART(2, uart_acc).has_value());
    EXPECT_TRUE(server.registerI2S(2, i2s_acc).has_value());
    EXPECT_EQ(uart_acc.rx().getConfig().lock_wait.microseconds(), 456000u);
    EXPECT_EQ(i2s_acc.rx().getConfig().lock_wait.microseconds(), 456000u);
}

class UnopenedRemoteSpiBus : public spi::Bus_remote {
public:
    using spi::Bus_remote::Bus_remote;
    using spi::Bus_remote::endOperationBackend;
};
class RemoteSpiContext : public spi::MasterAccessor {
public:
    using spi::MasterAccessor::MasterAccessor;
    auto& context()
    {
        return _context;
    }
};
TEST(RemoteAtomicTransfer, UnopenedSpiCloseOwnsNoTermination)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    UnopenedRemoteSpiBus backend{session, 0};
    RemoteSpiContext accessor{backend, spi::MasterAccessConfig{}};
    accessor.context().runtime.ending = bus::EndState::Unknown;
    auto ended                        = backend.endOperationBackend(accessor.context());
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    EXPECT_EQ(accessor.context().runtime.ending, bus::EndState::NotRun);
}

TEST(RemoteAtomicTransfer, SpiEndReportsLocalTransportAndPeerTimeouts)
{
    for (bool local_transport_timeout : {false, true}) {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
        remote::RemoteServerHandler handler;
        uint8_t scratch[remote::kMaxScriptSize];
        remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
        SplitRxSPIBus device_bus{64};
        spi::MasterAccessor device_acc{device_bus, spi::MasterAccessConfig{}};
        ASSERT_TRUE(server.registerSPI(0, device_acc).has_value());
        attachRealServer(session, adapter, handler, server);
        spi::Bus_remote host_bus{session, 0};
        spi::MasterAccessor host{host_bus, spi::MasterAccessConfig{}};
        auto begun = host.beginAccess();
        ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
        // Stop polling the real server only after opening the remote transaction.
        if (local_transport_timeout) {
            auto cfg                = session.getConfig();
            cfg.response_timeout_ms = 5;
            session.setConfig(cfg);
            session.setPeerPoll(nullptr, nullptr);
        } else {
            device_bus.end_error = error::error_t::TIMEOUT_ERROR;
        }
        auto ended = host.endAccess();
        EXPECT_EQ(m5hal_test_support::resultOperation(ended), error::error_t::TIMEOUT_ERROR);
        EXPECT_EQ(m5hal_test_support::resultError(ended), error::error_t::TIMEOUT_ERROR);
        if (local_transport_timeout) {
            EXPECT_TRUE(device_acc.inAccess());
            attachRealServer(session, adapter, handler, server);
            auto reopened = host.beginAccess(bus::WaitFor::ms(1000));
            ASSERT_TRUE(reopened.has_value()) << error::toString(reopened.error());
            auto finished = host.endAccess();
            ASSERT_TRUE(finished.has_value()) << error::toString(finished.error());
            EXPECT_FALSE(device_acc.inAccess());
        }
    }
}

TEST(RemoteAtomicTransfer, EmptySourceDistinguishesWouldBlockFromFinalUnderflow)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);
    spi::Bus_remote bus{session, 0};
    spi::MasterAccessConfig cfg{};
    spi::TransferDesc desc;
    spi::MasterAccessor accessor{bus, cfg};
    auto begun = accessor.beginAccess(::m5::hal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
    peer.requests.clear();

    EmptyStateSource open{false};
    auto waiting = accessor.transfer(desc, &open, 1, nullptr, 0);
    ASSERT_FALSE(waiting.has_value());
    EXPECT_EQ(waiting.error(), error::error_t::WOULD_BLOCK);
    EXPECT_TRUE(peer.requests.empty());

    EmptyStateSource closed{true};
    auto drained = accessor.transfer(desc, &closed, 1, nullptr, 0);
    ASSERT_FALSE(drained.has_value());
    EXPECT_EQ(drained.error(), error::error_t::BUFFER_UNDERFLOW);
    EXPECT_TRUE(peer.requests.empty());
    auto ended = accessor.endAccess();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(ended)) << "err=" << error::toString(m5hal_test_support::resultOperation(ended));
}

TEST(RemoteServerStreamTransfer, SPIProxySelectsInlineAndStreamsAFullDisplayUnderOneAccess)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    PacedSPIBus device_bus;
    spi::MasterAccessor device{device_bus, spi::MasterAccessConfig{}};
    auto registered = server.registerSPI(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    spi::Bus_remote proxy{session, 0};
    spi::MasterAccessor accessor{proxy, spi::MasterAccessConfig{}};
    auto begun = accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
    const auto limit              = remote::kMaxAtomicSPITx;
    constexpr size_t screen_bytes = 320 * 240 * 2;
    std::vector<uint8_t> tx;
    spi::TransferDesc desc{};
    size_t writes = 0;
    for (const auto count : {limit, limit + 1, screen_bytes}) {
        SCOPED_TRACE(count);
        const size_t offset = tx.size();
        tx.resize(offset + count);
        for (size_t i = offset; i < tx.size(); ++i) {
            tx[i] = static_cast<uint8_t>(23 * i + i / 32768);
        }
        desc.command          = static_cast<uint32_t>(0x2A + writes);
        desc.command_bytes    = 1;
        desc.address          = 0x1234;
        desc.address_bytes    = 2;
        desc.dummy_cycles     = 3;
        desc.command_dc_level = 0;
        desc.address_dc_level = 1;
        desc.data_dc_level    = 1;
        auto result           = accessor.transfer(desc, {tx.data() + offset, count}, {});
        ASSERT_TRUE(result.has_value()) << error::toString(result.error());
        EXPECT_EQ(result->tx, count);
        EXPECT_EQ(device_bus.transfer_calls, ++writes);
        EXPECT_EQ(device_bus.stream_calls, writes - 1);
        EXPECT_TRUE(device.inAccess());
    }
    auto ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    EXPECT_FALSE(device.inAccess());
    EXPECT_TRUE(device_bus.tx_bytes == tx);
    ASSERT_EQ(device_bus.commands.size(), 3u);
    for (size_t i = 0; i < device_bus.commands.size(); ++i) {
        const auto& command = device_bus.commands[i];
        EXPECT_EQ(command.command, 0x2Au + i);
        EXPECT_EQ(command.command_bytes, 1u);
        EXPECT_EQ(command.address, 0x1234u);
        EXPECT_EQ(command.address_bytes, 2u);
        EXPECT_EQ(command.dummy_cycles, 3u);
        EXPECT_EQ(command.command_dc_level, 0);
        EXPECT_EQ(command.address_dc_level, 1);
        EXPECT_EQ(command.data_dc_level, 1);
    }
    EXPECT_EQ(std::count(device_bus.events.begin(), device_bus.events.end(), PacedSPIBus::Event::Begin), 1);
    EXPECT_EQ(std::count(device_bus.events.begin(), device_bus.events.end(), PacedSPIBus::Event::End), 1);
}

TEST(RemoteServerStreamTransfer, RawI2CStreamTransferIsRejectedWithoutBusActivity)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PatternI2CBus device_bus{0x42, frame::kMaxDataPayload};
    i2c::MasterAccessConfig device_cfg{};
    i2c::MasterAccessor device_acc{device_bus, device_cfg};
    auto reg = server.registerI2C(0, device_acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());
    handler.server = &server;

    static constexpr uint8_t kStreamId = 1;
    uint8_t meta[]                     = {0};
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e = enc.streamTransfer(types::bus_kind_t::I2C, 0, kStreamId, 0, 1, {meta, sizeof(meta)});
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto handled = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 11,
                                                        {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_FALSE(server.responseDeferred());
    ASSERT_EQ(capture.frames.size(), 1u);
    bytecode::BytecodeRunner response{mem::defaultAllocator()};
    response.setReceiveOnly(true);
    auto decoded = response.run({capture.frames[0].payload.data(), capture.frames[0].payload.size()});
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(response.reportedStatus(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(device_bus.transfer_calls, 0u);
}

TEST(RemoteTransferWire, ZeroLengthI2CProbeReachesRemoteBus)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PatternI2CBus device_bus{0x42, frame::kMaxDataPayload};
    i2c::MasterAccessConfig device_cfg{};
    i2c::MasterAccessor device_acc{device_bus, device_cfg};
    auto reg = server.registerI2C(0, device_acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());
    attachRealServer(session, adapter, handler, server);

    i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};

    auto ack = host_bus.probe(0x42, ::m5::hal::v2::bus::WaitFor::ms(50), 100000);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(ack)) << "err=" << error::toString(m5hal_test_support::resultError(ack));
    EXPECT_EQ(device_bus.probe_calls, 1u);
    EXPECT_EQ(device_bus.last_addr, 0x42u);

    auto nack = host_bus.probe(0x21, ::m5::hal::v2::bus::WaitFor::ms(50), 100000);
    ASSERT_FALSE(m5hal_test_support::resultCompleted(nack));
    EXPECT_EQ(m5hal_test_support::resultError(nack), error::error_t::I2C_NO_ACK)
        << "err=" << error::toString(m5hal_test_support::resultError(nack));
    EXPECT_EQ(device_bus.last_addr, 0x21u);
}

TEST(RemoteTransferWire, IndependentI2cProbeIgnoresUnrepresentableStallLimit)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PatternI2CBus device_bus{0x42, frame::kMaxDataPayload};
    i2c::MasterAccessor device{device_bus, i2c::MasterAccessConfig{}};
    const auto registered = server.registerI2C(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    attachRealServer(session, adapter, handler, server);

    i2c::Bus_remote proxy{session, 0, i2c::IBusConfig{}};
    const auto cfg = i2c::MasterAccessConfig{}
                         .setAddress(0x42)
                         .setLockWait(bus::WaitFor::ms(50))
                         .setStallLimit(bus::WaitFor::ms(UINT64_MAX));
    i2c::MasterAccessor host{proxy, cfg};
    auto probe = host.probe();
    ASSERT_TRUE(probe.has_value()) << error::toString(probe.error());
    EXPECT_EQ(device_bus.probe_calls, 1u);

    const auto begun = host.beginAccess();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    const auto empty = host.transfer(i2c::TransferDesc{}, nullptr, 0, nullptr, 0);
    const auto ended = host.endAccess();
    ASSERT_FALSE(empty.has_value());
    EXPECT_EQ(empty.error(), error::error_t::UNSUPPORTED);
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    EXPECT_EQ(device_bus.probe_calls, 1u);
}

TEST(RemoteServerStreamTransfer, HelloAbortsPendingStream)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = m5::hal::v2::bus::WaitFor::ms(100);
    RecordingI2SBus bus{37};
    i2s::TxAccessor tx{bus, cfg};
    auto reg = server.registerI2S(0, tx);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e = enc.busWait(types::bus_kind_t::I2S, 0, bus::WaitFor::ms(1000));
    if (e.has_value()) e = enc.streamTransfer(types::bus_kind_t::I2S, 0, 1, 8, 0, {});
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto first = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 3, {script_buf, script.written()},
                                                      pair.enc_b, pair.dec_b);
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    EXPECT_TRUE(server.responseDeferred());

    auto hello = remote::RemoteServerHandler::handler(&handler, frame::Kind::HelloReq, 4, {}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_EQ(capture.frames[0].kind, frame::Kind::HelloResp);
    capture.frames.clear();

    auto second = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 5,
                                                       {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_TRUE(server.responseDeferred());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    server.abortPendingStream();
}

TEST(RemoteServerStreamTransfer, PendingStreamStallTimesOut)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    server.setPendingStreamTimeout(10);

    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = m5::hal::v2::bus::WaitFor::ms(100);
    RecordingI2SBus bus{37};
    i2s::TxAccessor tx{bus, cfg};
    auto reg = server.registerI2S(0, tx);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e = enc.busWait(types::bus_kind_t::I2S, 0, bus::WaitFor::ms(1000));
    if (e.has_value()) e = enc.streamTransfer(types::bus_kind_t::I2S, 0, 2, 8, 0, {});
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto handled = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 6,
                                                        {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    EXPECT_TRUE(server.responseDeferred());

    auto first_poll = server.poll(pair.enc_b, 100);
    ASSERT_TRUE(first_poll.has_value()) << "err=" << error::toString(first_poll.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    auto edge_poll = server.poll(pair.enc_b, 110);
    ASSERT_TRUE(edge_poll.has_value()) << "err=" << error::toString(edge_poll.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    for (size_t i = 0; i < data::BlockSource::kMaxBlocks; ++i) {
        auto queued = pair.enc_b.writeDelimiter();
        ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
    }
    auto timed_out = server.poll(pair.enc_b, 111);
    ASSERT_TRUE(timed_out.has_value()) << error::toString(timed_out.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    auto replied = server.poll(pair.enc_b, 112);
    ASSERT_TRUE(replied.has_value()) << error::toString(replied.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_EQ(capture.frames[0].kind, frame::Kind::Response);
    EXPECT_EQ(capture.frames[0].seq, 6);

    bytecode::BytecodeRunner runner{mem::defaultAllocator()};
    runner.setReceiveOnly(true);
    auto run = runner.run({capture.frames[0].payload.data(), capture.frames[0].payload.size()});
    ASSERT_TRUE(run.has_value()) << "err=" << error::toString(run.error());
    ASSERT_TRUE(runner.statusReported());
    EXPECT_EQ(runner.reportedStatus(), error::error_t::TIMEOUT_ERROR);
    capture.frames.clear();

    auto second = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 7,
                                                       {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_TRUE(server.responseDeferred());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    server.abortPendingStream();
}

TEST(RemoteServerStreamTransfer, RawSPIStreamTransferIsRejectedWithoutBusActivity)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    SplitRxSPIBus bus{2};
    spi::MasterAccessConfig cfg{};
    spi::MasterAccessor acc{bus, cfg};
    auto reg = server.registerSPI(0, acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    uint8_t spi_meta[15] = {};
    auto e               = enc.streamTransfer(types::bus_kind_t::SPI, 0, 2, 3, 5, {spi_meta, sizeof(spi_meta)});
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto handled = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 10,
                                                        {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_FALSE(server.responseDeferred());
    ASSERT_EQ(capture.frames.size(), 1u);
    bytecode::BytecodeRunner response{mem::defaultAllocator()};
    response.setReceiveOnly(true);
    auto decoded = response.run({capture.frames[0].payload.data(), capture.frames[0].payload.size()});
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(response.reportedStatus(), error::error_t::UNSUPPORTED);
    EXPECT_TRUE(bus.tx_bytes.empty());
    EXPECT_EQ(bus.rx_cursor, 0u);
}

class SPIStreamRequests {
public:
    static constexpr uint8_t stream_id = 1;

    SPIStreamRequests()
    {
        handler.server = &server;
        pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &responses);
    }

    ~SPIStreamRequests()
    {
        (void)handler.resetConnection();
    }

    template <class Build>
    result_t<void> request(Build build)
    {
        uint8_t buffer[remote::kMaxScriptSize];
        data::MemorySink sink{buffer, sizeof(buffer)};
        bytecode::BytecodeEncoder encoder{sink};
        auto encoded = build(encoder);
        if (encoded.has_value()) encoded = encoder.end();
        if (!encoded.has_value()) return encoded;
        return remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, ++_seq, {buffer, sink.written()},
                                                    pair.enc_b, pair.dec_b);
    }

    result_t<void> start(size_t count, uint8_t bus_id = 0)
    {
        return request([&](auto& encoder) -> result_t<void> {
            auto encoded = encoder.busWait(types::bus_kind_t::SPI, bus_id, bus::WaitFor::ms(1000));
            if (!encoded.has_value()) return encoded;
            const uint8_t meta[15] = {0, 0, 1, 1, 0x2c, 0, 0, 0, 0x12, 0x34, 0, 0, 1, 2, 3};
            return encoder.streamTransfer(types::bus_kind_t::SPI, bus_id, stream_id, count, 0, {meta, sizeof(meta)});
        });
    }

    result_t<void> begin()
    {
        return request([](auto& encoder) -> result_t<void> {
            auto result = encoder.busWait(types::bus_kind_t::SPI, 0, bus::WaitFor::ms(1000));
            if (!result.has_value()) return result;
            return encoder.busBeginTransaction(types::bus_kind_t::SPI, 0);
        });
    }

    result_t<void> end()
    {
        return request([](auto& encoder) { return encoder.busEndTransaction(types::bus_kind_t::SPI, 0); });
    }

    void receive(data::ConstDataSpan bytes, uint8_t id = stream_id)
    {
        auto queued = pair.enc_a.writeFrame(frame::Kind::Data, id, bytes);
        ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
        pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);
    }

    void poll(uint32_t now)
    {
        auto pumped = server.poll(pair.enc_b, now);
        ASSERT_TRUE(pumped.has_value()) << error::toString(pumped.error());
    }

    void expectResponse(error::error_t expected, std::optional<bus::EndState> ending = std::nullopt,
                        error::error_t ending_error             = error::error_t::OK,
                        std::optional<bus::TransferStage> stage = std::nullopt)
    {
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        ASSERT_EQ(responses.frames.size(), 1u);
        const auto& frame = responses.frames.front();
        EXPECT_EQ(frame.kind, frame::Kind::Response);
        EXPECT_EQ(frame.seq, _seq);
        bytecode::BytecodeRunner response{mem::defaultAllocator()};
        auto status = remote::detail::decodeResponseStatus({frame.payload.data(), frame.payload.size()}, &response);
        EXPECT_EQ(m5hal_test_support::resultError(status), expected);
        if (ending.has_value()) {
            ASSERT_TRUE(response.outcomeReported());
            EXPECT_EQ(response.reportedOutcome().operation(), expected);
            EXPECT_EQ(response.reportedOutcome().ending(), *ending);
            EXPECT_EQ(response.reportedOutcome().endingError(), ending_error);
            if (stage.has_value()) EXPECT_EQ(response.reportedOutcome().stage(), *stage);
        }
        responses.frames.clear();
    }

    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    MuxFrameCapture responses;

private:
    uint8_t _seq = 0;
};

TEST(RemoteServerStreamTransfer, SPIGapAllowsAnotherStreamAndRejectsCompetingSPIRequest)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());

    auto started = rig.start(8);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    EXPECT_TRUE(rig.server.responseDeferred());
    rig.poll(0);
    EXPECT_TRUE(accessor.inAccess());
    EXPECT_EQ(device.transfer_calls, 1u);
    ASSERT_EQ(device.commands.size(), 1u);
    EXPECT_EQ(device.commands[0].command, 0x2cu);

    uint8_t aux_buffer[3]{};
    data::MemorySink aux{aux_buffer, sizeof(aux_buffer)};
    ASSERT_TRUE(rig.pair.dec_b.setSink(2, aux));
    const uint8_t other[]{7, 3, 2};
    rig.receive({other, sizeof(other)}, 2);
    rig.poll(100);
    EXPECT_EQ(aux.written(), sizeof(other));
    EXPECT_TRUE(std::equal(std::begin(other), std::end(other), aux_buffer));
    EXPECT_TRUE(accessor.inAccess());

    auto competing = rig.request([](auto& encoder) -> result_t<void> {
        auto encoded = encoder.busWait(types::bus_kind_t::SPI, 0, bus::WaitFor::ms(0));
        if (!encoded.has_value()) return encoded;
        return encoder.transfer(0, spi::TransferDesc{}, {}, 0);
    });
    ASSERT_TRUE(competing.has_value()) << error::toString(competing.error());
    rig.expectResponse(error::error_t::BUSY);
    EXPECT_EQ(device.transfer_calls, 1u);

    const uint8_t payload[]{1, 4, 9, 16, 25, 36, 49, 64};
    rig.receive({payload, 3});
    rig.poll(101);
    rig.poll(102);
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 4, 9}));
    EXPECT_TRUE(accessor.inAccess());
    rig.receive({payload + 3, 5});
    rig.poll(103);
    rig.poll(104);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(device.tx_bytes, std::vector<uint8_t>(std::begin(payload), std::end(payload)));
    EXPECT_EQ(device.transfer_calls, 1u);
    EXPECT_EQ(device.events, (std::vector<PacedSPIBus::Event>{PacedSPIBus::Event::Begin, PacedSPIBus::Event::Start,
                                                              PacedSPIBus::Event::Drain, PacedSPIBus::Event::Drain,
                                                              PacedSPIBus::Event::End}));
    rig.pair.dec_b.clearSink(2);
}

TEST(RemoteServerStreamTransfer, SPIIdleTimeoutDrainsAndTheSameBusIsReusable)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    rig.server.setPendingStreamTimeout(5);
    auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    const uint8_t prefix[]{1, 2, 3};
    rig.receive({prefix, sizeof(prefix)});
    rig.poll(4);
    rig.poll(10);
    rig.poll(11);
    rig.expectResponse(error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), nullptr);
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));

    auto again = rig.start(3);
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    rig.receive({prefix, sizeof(prefix)});
    rig.poll(12);
    rig.poll(13);
    rig.expectResponse(error::error_t::OK);
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 2, 3, 1, 2, 3}));
    EXPECT_FALSE(accessor.inAccess());
}

TEST(RemoteServerStreamTransfer, SPITimeoutClearsNestedProtocolTransaction)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    const auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    rig.server.setPendingStreamTimeout(5);
    for (int i = 0; i < 2; ++i) {
        const auto begun = rig.begin();
        ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
        rig.expectResponse(error::error_t::OK);
    }
    ASSERT_TRUE(accessor.inAccess());
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.poll(4);
    rig.poll(10);
    rig.poll(11);
    rig.expectResponse(error::error_t::TIMEOUT_ERROR, bus::EndState::Released);
    EXPECT_FALSE(accessor.inAccess());

    const auto again = rig.begin();
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    rig.expectResponse(error::error_t::OK);
    EXPECT_TRUE(accessor.inAccess());
    const auto ended = rig.end();
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    rig.expectResponse(error::error_t::OK, bus::EndState::Released);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(std::count(device.events.begin(), device.events.end(), PacedSPIBus::Event::Begin), 2);
}

TEST(RemoteServerStreamTransfer, SPIProxyRequiresNewAccessAfterPeerRelease)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    PacedSPIBus device_bus;
    spi::MasterAccessor device{device_bus, spi::MasterAccessConfig{}};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    server.setPendingStreamTimeout(100);
    const auto registered = server.registerSPI(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    spi::Bus_remote proxy{session, 0};
    spi::MasterAccessor host{proxy, spi::MasterAccessConfig{}};
    const auto begun = host.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    const std::array<uint8_t, 300> prefix{};
    data::MemorySource source{prefix.data(), prefix.size()};
    const auto failed = host.transfer(spi::TransferDesc{}, &source, 1000, nullptr, 0);
    EXPECT_EQ(m5hal_test_support::resultError(failed), error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(device.inAccess());
    EXPECT_EQ(device_bus.tx_bytes.size(), prefix.size());

    const uint8_t small[10]{};
    const auto calls    = device_bus.transfer_calls;
    const auto rejected = host.transfer(spi::TransferDesc{}, {small, sizeof(small)}, {});
    EXPECT_EQ(m5hal_test_support::resultError(rejected), error::error_t::INVALID_STATE);
    EXPECT_EQ(device_bus.transfer_calls, calls);
    auto ended = host.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));

    device_bus.events.clear();
    const auto again = host.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_TRUE(device.inAccess());
    for (int i = 0; i < 2; ++i) {
        const auto sent = host.transfer(spi::TransferDesc{}, {small, sizeof(small)}, {});
        ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
        EXPECT_TRUE(device.inAccess());
    }
    ended = host.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    EXPECT_EQ(std::count(device_bus.events.begin(), device_bus.events.end(), PacedSPIBus::Event::Begin), 1);
    EXPECT_EQ(std::count(device_bus.events.begin(), device_bus.events.end(), PacedSPIBus::Event::End), 1);
}

TEST(RemoteServerStreamTransfer, SPIProxyFencesDataWhenTerminalResponseIsLost)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    PacedSPIBus device_bus;
    spi::MasterAccessor device{device_bus, spi::MasterAccessConfig{}};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server::Config config;
    config.max_bus_timeout_ms = 250;
    remote::Server server{{scratch, sizeof(scratch)}, config};
    server.setPendingStreamTimeout(60);
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    const auto registered = server.registerSPI(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    auto session_config                 = session.getConfig();
    session_config.stream_quarantine_ms = 250;
    session.setConfig(session_config);

    struct Peer {
        remote::RemoteServerAdapter& adapter;
        remote::RemoteServerHandler& handler;
        data::Source& response_wire;
        data::MuxFrameDecoder discard{mem::defaultAllocator()};
        bool drop                = false;
        size_t requests          = 0;
        size_t dropped_responses = 0;
    } peer{adapter, handler, pair.wire_ba.source()};
    peer.discard.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind == frame::Kind::Response) ++static_cast<Peer*>(ctx)->dropped_responses;
        },
        &peer);
    adapter.setHandler(
        [](void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload, data::MuxFrameEncoder& enc,
           data::MuxFrameDecoder& dec) {
            auto& peer = *static_cast<Peer*>(ctx);
            if (kind == frame::Kind::Request) ++peer.requests;
            return remote::RemoteServerHandler::handler(&peer.handler, kind, seq, payload, enc, dec);
        },
        &peer);
    session.setPeerPoll(
        [](void* ctx) {
            auto& peer = *static_cast<Peer*>(ctx);
            (void)peer.adapter.service();
            if (peer.drop) (void)peer.discard.pump(peer.response_wire);
        },
        &peer);

    const auto hello = session.hello();
    ASSERT_TRUE(hello.has_value()) << error::toString(hello.error());
    spi::Bus_remote proxy{session, 0};
    spi::MasterAccessor host{proxy, spi::MasterAccessConfig{}};
    const auto begun = host.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    const uint8_t prefix[]{1, 2, 3};
    data::MemorySource source{prefix, sizeof(prefix)};
    peer.drop            = true;
    const auto timed_out = host.transfer(spi::TransferDesc{}, &source, 1000, nullptr, 0);
    peer.drop            = false;
    EXPECT_EQ(m5hal_test_support::resultError(timed_out), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(peer.dropped_responses, 1u);
    EXPECT_FALSE(device.inAccess());
    EXPECT_EQ(device_bus.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));

    const auto requests = peer.requests;
    const auto rejected = host.transfer(spi::TransferDesc{}, {prefix, 1}, {});
    EXPECT_EQ(m5hal_test_support::resultError(rejected), error::error_t::INVALID_STATE);
    EXPECT_EQ(peer.requests, requests);
    EXPECT_EQ(device_bus.transfer_calls, 1u);
    const auto released = host.endAccess();
    EXPECT_EQ(m5hal_test_support::resultError(released), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(peer.requests, requests + 1);
    EXPECT_FALSE(host.inAccess());
    const auto again = host.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    const auto ended = host.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
}

TEST(RemoteServerStreamTransfer, SPIProxyKeepsAccessAfterLocalAndUnsupportedStreamFailures)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    PacedSPIBus device_bus;
    device_bus.supported = false;
    spi::MasterAccessor device{device_bus, spi::MasterAccessConfig{}};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    const auto registered = server.registerSPI(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    spi::Bus_remote proxy{session, 0};
    spi::MasterAccessor host{proxy, spi::MasterAccessConfig{}};
    const auto begun = host.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());

    std::array<uint8_t, remote::kMaxAtomicSPITx + 1> bytes{};
    std::array<uint8_t, data::MuxFrameEncoder::kMaxStreams> slots{};
    for (auto& id : slots) {
        id = session.attachStream(nullptr, nullptr);
        ASSERT_NE(id, 0xff);
    }
    const auto no_slot = host.transfer(spi::TransferDesc{}, {bytes.data(), bytes.size()}, {});
    EXPECT_EQ(m5hal_test_support::resultError(no_slot), error::error_t::OUT_OF_RESOURCE);
    for (auto id : slots) session.detachStream(id);
    const auto unsupported = host.transfer(spi::TransferDesc{}, {bytes.data(), bytes.size()}, {});
    EXPECT_EQ(m5hal_test_support::resultError(unsupported), error::error_t::UNSUPPORTED);
    EXPECT_TRUE(device.inAccess());
    const auto sent = host.transfer(spi::TransferDesc{}, {bytes.data(), 1}, {});
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    EXPECT_EQ(sent->tx, 1u);
    EXPECT_TRUE(device.inAccess());
    const auto ended = host.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    EXPECT_FALSE(device.inAccess());
    EXPECT_EQ(device_bus.events, (std::vector<PacedSPIBus::Event>{PacedSPIBus::Event::Begin, PacedSPIBus::Event::Start,
                                                                  PacedSPIBus::Event::End}));
}

TEST(RemoteServerStreamTransfer, SPIRejectsAnAccessorRegisteredUnderAnotherBusId)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    const auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    EXPECT_EQ(m5hal_test_support::resultError(rig.server.registerSPI(1, accessor)), error::error_t::INVALID_STATE);
    EXPECT_FALSE(rig.server.runner().hasBinding(types::bus_kind_t::SPI, 1));
    EXPECT_EQ(device.transfer_calls, 1u);
}

TEST(RemoteServerStreamTransfer, SPITimeoutLetsAnotherStreamProgressWhileDmaDrains)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    const auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    rig.server.setPendingStreamTimeout(5);
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    const uint8_t prefix[]{1, 2, 3};
    rig.receive({prefix, sizeof(prefix)});
    rig.poll(4);
    device.hold_dma = true;
    auto* cancelled = static_cast<data::BlockSource*>(rig.pair.dec_b.source(SPIStreamRequests::stream_id));
    ASSERT_NE(cancelled, nullptr);
    rig.receive({prefix, sizeof(prefix)});
    ASSERT_EQ(cancelled->totalBuffered(), sizeof(prefix));
    rig.poll(10);
    rig.poll(11);
    EXPECT_TRUE(accessor.inAccess());
    EXPECT_FALSE(device.waited_before_dma_returned);
    EXPECT_EQ(rig.pair.enc_b.output().blockCount(), 0u);
    EXPECT_EQ(cancelled->totalBuffered(), 0u);
    EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), cancelled);
    // A full window of in-flight Data must leave credit for a live stream.
    for (size_t i = 0; i < data::BlockSource::kMaxBlocks; ++i) rig.receive({prefix, 1});
    auto* other = rig.pair.dec_b.createBlockStream(2);
    ASSERT_NE(other, nullptr);
    EXPECT_EQ(rig.pair.dec_b.blockStreamFreeSlots(), data::BlockSource::kMaxBlocks);
    EXPECT_EQ(cancelled->totalBuffered(), 0u);
    rig.receive({prefix, sizeof(prefix)}, 2);
    rig.poll(12);
    auto received = other->peek(sizeof(prefix));
    ASSERT_TRUE(received.has_value()) << error::toString(received.error());
    EXPECT_EQ(received->size, sizeof(prefix));
    rig.pair.dec_b.destroyStream(2);
    EXPECT_TRUE(accessor.inAccess());
    EXPECT_TRUE(device.tx_bytes.empty());
    // Late SPI data must not stage any new DMA during cancellation.
    rig.receive({prefix, sizeof(prefix)});
    device.hold_dma = false;
    rig.poll(13);
    rig.expectResponse(error::error_t::TIMEOUT_ERROR, bus::EndState::Released);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));
}

TEST(RemoteServerStreamTransfer, SPIPersistentDmaReapErrorRespondsAndLetsAnotherBusStream)
{
    PacedSPIBus device, other_device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    spi::MasterAccessor other{other_device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    registered = rig.server.registerSPI(1, other);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    rig.server.setPendingStreamTimeout(5);
    auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    const uint8_t prefix[]{1, 2, 3};
    rig.receive({prefix, sizeof(prefix)});
    rig.poll(4);
    device.hold_dma = true;
    rig.poll(10);
    device.reap_error = error::error_t::IO_ERROR;
    rig.poll(11);
    rig.expectResponse(error::error_t::TIMEOUT_ERROR, bus::EndState::Stuck, error::error_t::IO_ERROR);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(device.dmaBytes(), sizeof(prefix));
    EXPECT_EQ(device.events.back(), PacedSPIBus::Event::Start);
    EXPECT_FALSE(device.waited_before_dma_returned);
    const auto end = rig.end();
    ASSERT_TRUE(end.has_value()) << error::toString(end.error());
    rig.expectResponse(error::error_t::IO_ERROR);
    EXPECT_EQ(device.dmaBytes(), sizeof(prefix));

    started = rig.start(sizeof(prefix), 1);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.receive({prefix, sizeof(prefix)});
    rig.poll(12);
    rig.poll(13);
    rig.expectResponse(error::error_t::OK, bus::EndState::Released);
    EXPECT_EQ(other_device.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));
    EXPECT_EQ(device.dmaBytes(), sizeof(prefix));
}

TEST(RemoteServerStreamTransfer, SPIChecksDeferredSupportUnderAccessLockBeforePhysicalBegin)
{
    PacedSPIBus device;
    device.lose_deferred_on_lock = true;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    const auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.expectResponse(error::error_t::UNSUPPORTED, bus::EndState::NotRun, error::error_t::OK,
                       bus::TransferStage::Begin);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_TRUE(device.events.empty());
    EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), nullptr);
}

TEST(RemoteServerStreamTransfer, SPIBeginFailureReportsStuckAndAllowsEndRecovery)
{
    for (bool explicit_begin : {false, true}) {
        SCOPED_TRACE(explicit_begin);
        PacedSPIBus device;
        spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
        SPIStreamRequests rig;
        const auto registered = rig.server.registerSPI(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        device.begin_error = error::error_t::IO_ERROR;
        device.end_stuck   = true;
        const auto started = explicit_begin ? rig.begin() : rig.start(12);
        ASSERT_TRUE(started.has_value()) << error::toString(started.error());
        rig.expectResponse(error::error_t::IO_ERROR, bus::EndState::Stuck, error::error_t::INVALID_ARGUMENT,
                           bus::TransferStage::Begin);
        EXPECT_FALSE(accessor.inAccess());
        EXPECT_EQ(device.transfer_calls, 0u);

        const auto retry = explicit_begin ? rig.begin() : rig.start(12);
        ASSERT_TRUE(retry.has_value()) << error::toString(retry.error());
        rig.expectResponse(error::error_t::INVALID_ARGUMENT, bus::EndState::Stuck, error::error_t::INVALID_ARGUMENT,
                           bus::TransferStage::Begin);
        EXPECT_EQ(device.recoveries, 1u);
        device.end_stuck = false;
        const auto ended = rig.end();
        ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
        rig.expectResponse(error::error_t::OK, bus::EndState::Released);
        EXPECT_EQ(device.recoveries, 2u);
    }
}

TEST(RemoteServerStreamTransfer, SPIStartErrorKeepsReleasedAndStuckOutcomes)
{
    for (bool stuck : {false, true}) {
        SCOPED_TRACE(stuck);
        PacedSPIBus device;
        spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
        SPIStreamRequests rig;
        const auto registered = rig.server.registerSPI(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        device.start_error = error::error_t::IO_ERROR;
        device.end_stuck   = stuck;
        const auto started = rig.start(12);
        ASSERT_TRUE(started.has_value()) << error::toString(started.error());
        rig.expectResponse(error::error_t::IO_ERROR, stuck ? bus::EndState::Stuck : bus::EndState::Released,
                           stuck ? error::error_t::INVALID_ARGUMENT : error::error_t::OK);
        EXPECT_FALSE(accessor.inAccess());
        EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), nullptr);
        if (stuck) {
            device.end_stuck = false;
            const auto ended = rig.end();
            ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
            rig.expectResponse(error::error_t::OK, bus::EndState::Released);
            EXPECT_EQ(device.recoveries, 1u);
        }
    }
}

TEST(RemoteServerStreamTransfer, SPIUnconfiguredAccessorCannotStartStream)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor;
    const auto bound = accessor.bind(device);
    ASSERT_TRUE(bound.has_value()) << error::toString(bound.error());
    SPIStreamRequests rig;
    const auto registered = rig.server.runner().registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.expectResponse(error::error_t::INVALID_STATE, bus::EndState::NotRun);
    EXPECT_TRUE(device.events.empty());
    EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), nullptr);
}

TEST(RemoteServerStreamTransfer, SPIStuckTransactionAllowsEndToRetryRecovery)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    const auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    const auto begun = rig.begin();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    rig.expectResponse(error::error_t::OK);

    device.start_error = error::error_t::IO_ERROR;
    device.end_stuck   = true;
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.expectResponse(error::error_t::IO_ERROR, bus::EndState::Stuck, error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(accessor.inAccess());
    const auto rejected = rig.begin();
    ASSERT_TRUE(rejected.has_value()) << error::toString(rejected.error());
    rig.expectResponse(error::error_t::INVALID_STATE);

    device.end_stuck = false;
    const auto ended = rig.end();
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    rig.expectResponse(error::error_t::OK, bus::EndState::Released);
    EXPECT_EQ(device.recoveries, 1u);
    const auto again = rig.begin();
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    rig.expectResponse(error::error_t::OK);
    EXPECT_TRUE(accessor.inAccess());
    const auto closed = rig.end();
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    rig.expectResponse(error::error_t::OK, bus::EndState::Released);
    EXPECT_FALSE(accessor.inAccess());
}

TEST(RemoteServerStreamTransfer, SPIServerDestructionClosesPendingAccess)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    {
        SPIStreamRequests rig;
        device.observed_decoder   = &rig.pair.dec_b;
        device.observed_stream_id = SPIStreamRequests::stream_id;
        const auto registered     = rig.server.registerSPI(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        const auto started = rig.start(12);
        ASSERT_TRUE(started.has_value()) << error::toString(started.error());
        const uint8_t prefix[]{1, 2, 3};
        rig.receive({prefix, sizeof(prefix)});
        rig.poll(4);
        EXPECT_TRUE(accessor.inAccess());
    }
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));
    EXPECT_EQ(device.events.back(), PacedSPIBus::Event::End);
}

TEST(RemoteServerStreamTransfer, SPIResetDrainsBeforeDestroyingStreamAndReleasingBus)
{
    enum class Cancel { Hello, Disconnect, BusRelease };
    for (auto cancel : {Cancel::Hello, Cancel::Disconnect, Cancel::BusRelease}) {
        SCOPED_TRACE(static_cast<int>(cancel));
        PacedSPIBus device;
        remote::ServerPhysicalBusPool physical_pool;
        remote::ServerBusPool pool;
        SPIStreamRequests rig;
        pool.server      = &rig.server;
        pool.phys        = &physical_pool;
        rig.handler.pool = &pool;
        rig.server.setBusCreateHandler(&remote::ServerBusPool::handler, &pool);
        auto& slot      = pool.spi[0];
        slot.acc        = new (slot.acc_buf) spi::MasterAccessor{device, spi::MasterAccessConfig{}};
        slot.used       = true;
        auto registered = rig.server.registerSPI(0, *slot.acc);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        device.observed_binding   = &slot;
        device.observed_decoder   = &rig.pair.dec_b;
        device.observed_stream_id = SPIStreamRequests::stream_id;

        auto started = rig.start(8);
        ASSERT_TRUE(started.has_value()) << error::toString(started.error());
        const uint8_t prefix[]{0x11, 0x22, 0x33};
        rig.receive({prefix, sizeof(prefix)});
        rig.poll(1);
        EXPECT_TRUE(device.tx_bytes.empty());
        const uint8_t buffered[]{0x44, 0x55};
        rig.receive({buffered, sizeof(buffered)});

        result_t<void> stopped;
        if (cancel == Cancel::Hello) {
            stopped = remote::RemoteServerHandler::handler(&rig.handler, frame::Kind::HelloReq, 11, {}, rig.pair.enc_b,
                                                           rig.pair.dec_b);
        } else if (cancel == Cancel::Disconnect) {
            stopped = rig.handler.resetConnection();
        } else {
            stopped = rig.request([](auto& encoder) { return encoder.busRelease(types::bus_kind_t::SPI, 0); });
        }
        ASSERT_TRUE(stopped.has_value()) << error::toString(stopped.error());
        EXPECT_EQ(device.events, (std::vector<PacedSPIBus::Event>{PacedSPIBus::Event::Begin, PacedSPIBus::Event::Start,
                                                                  PacedSPIBus::Event::Drain, PacedSPIBus::Event::End}));
        EXPECT_EQ(device.tx_bytes, std::vector<uint8_t>(std::begin(prefix), std::end(prefix)));
        EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), nullptr);
        EXPECT_FALSE(slot.used);
        EXPECT_FALSE(rig.server.runner().hasBinding(types::bus_kind_t::SPI, 0));
    }
}

TEST(RemoteServerStreamTransfer, SPIPrescanRejectsUnsupportedStreamsBeforeEarlierInstructionsRun)
{
    struct Case {
        types::bus_kind_t kind;
        bool supported;
        uint32_t tx_len;
        uint32_t rx_len;
    };
    const Case cases[] = {{types::bus_kind_t::SPI, false, 3, 0},
                          {types::bus_kind_t::SPI, true, 3, 5},
                          {types::bus_kind_t::SPI, true, 0, 5},
                          {types::bus_kind_t::I2C, true, 3, 0}};
    for (const auto& c : cases) {
        SCOPED_TRACE(c.rx_len);
        PacedSPIBus device;
        device.supported = c.supported;
        spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
        SPIStreamRequests rig;
        auto registered = rig.server.registerSPI(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        auto requested = rig.request([&](auto& encoder) -> result_t<void> {
            auto encoded = encoder.busWait(types::bus_kind_t::SPI, 0, bus::WaitFor::ms(1000));
            if (encoded.has_value()) encoded = encoder.transfer(0, spi::TransferDesc{}, {}, 0);
            if (encoded.has_value()) encoded = encoder.busWait(c.kind, 0, bus::WaitFor::ms(1000));
            if (!encoded.has_value()) return encoded;
            const uint8_t meta[15]{};
            return encoder.streamTransfer(c.kind, 0, SPIStreamRequests::stream_id, c.tx_len, c.rx_len,
                                          {meta, sizeof(meta)});
        });
        ASSERT_TRUE(requested.has_value()) << error::toString(requested.error());
        rig.expectResponse(error::error_t::UNSUPPORTED);
        EXPECT_TRUE(device.events.empty());
        EXPECT_FALSE(accessor.inAccess());
    }
}

TEST(RemoteServerStreamTransfer, StreamTransferMustBeTerminal)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = m5::hal::v2::bus::WaitFor::ms(100);
    RecordingI2SBus bus{37};
    i2s::TxAccessor tx{bus, cfg};
    auto reg = server.registerI2S(0, tx);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e                        = enc.streamTransfer(types::bus_kind_t::I2S, 0, 3, 8, 0, {});
    const size_t configure_offset = script.written();
    if (e.has_value()) {
        e = enc.i2sConfig(0, cfg);
    }
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto handled = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 8,
                                                        {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    EXPECT_FALSE(server.responseDeferred());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_EQ(capture.frames[0].kind, frame::Kind::Response);
    EXPECT_EQ(capture.frames[0].seq, 8);
    EXPECT_EQ(bus.write_calls, 0u);

    bytecode::BytecodeRunner runner{mem::defaultAllocator()};
    runner.setReceiveOnly(true);
    auto run = runner.run({capture.frames[0].payload.data(), capture.frames[0].payload.size()});
    ASSERT_TRUE(run.has_value()) << "err=" << error::toString(run.error());
    ASSERT_TRUE(runner.statusReported());
    EXPECT_EQ(runner.reportedStatus(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(runner.reportedOffset(), configure_offset);
    capture.frames.clear();

    // rx-only stream transfers defer the response the same way, so the
    // terminal rule applies to them too: a later instruction's stored
    // slots would be dropped from the deferred Response.
    data::MemorySink rx_script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder rx_enc{rx_script};
    e                           = rx_enc.streamTransfer(types::bus_kind_t::I2S, 0, 5, 0, 8, {});
    const size_t rx_only_offset = rx_script.written();
    if (e.has_value()) {
        e = rx_enc.i2sConfig(0, cfg);
    }
    if (e.has_value()) {
        e = rx_enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto rx_handled = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 10,
                                                           {script_buf, rx_script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(rx_handled.has_value()) << "err=" << error::toString(rx_handled.error());
    EXPECT_FALSE(server.responseDeferred());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_EQ(capture.frames[0].kind, frame::Kind::Response);
    EXPECT_EQ(capture.frames[0].seq, 10);
    bytecode::BytecodeRunner rx_runner{mem::defaultAllocator()};
    rx_runner.setReceiveOnly(true);
    auto rx_run = rx_runner.run({capture.frames[0].payload.data(), capture.frames[0].payload.size()});
    ASSERT_TRUE(rx_run.has_value()) << "err=" << error::toString(rx_run.error());
    ASSERT_TRUE(rx_runner.statusReported());
    EXPECT_EQ(rx_runner.reportedStatus(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(rx_runner.reportedOffset(), rx_only_offset);
    capture.frames.clear();

    data::MemorySink second_script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder second_enc{second_script};
    e = second_enc.busWait(types::bus_kind_t::I2S, 0, bus::WaitFor::ms(1000));
    if (e.has_value()) e = second_enc.streamTransfer(types::bus_kind_t::I2S, 0, 4, 8, 0, {});
    if (e.has_value()) {
        e = second_enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto second = remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 9,
                                                       {script_buf, second_script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_TRUE(server.responseDeferred());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    server.abortPendingStream();
}

TEST(MuxRemoteSession, AttachStreamTxOnly)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    const uint8_t raw[] = {0x11, 0x22, 0x33};
    data::MemorySource src{raw, sizeof(raw)};

    uint8_t id = session.attachStream(&src, nullptr);
    EXPECT_NE(id, 0xFF);

    session.detachStream(id);
}

TEST(MuxRemoteSession, AttachStreamRxOnly)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    uint8_t rx_buf[64] = {};
    data::MemorySink sink{rx_buf, sizeof(rx_buf)};

    uint8_t id = session.attachStream(nullptr, &sink);
    EXPECT_NE(id, 0xFF);

    session.detachStream(id);
}

TEST(MuxRemoteSession, AttachStreamBidirectional)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    const uint8_t tx_data[] = {0xAA, 0xBB};
    data::MemorySource tx_src{tx_data, sizeof(tx_data)};
    uint8_t rx_buf[64] = {};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};

    uint8_t id = session.attachStream(&tx_src, &rx_sink);
    EXPECT_NE(id, 0xFF);

    EXPECT_EQ(session.encoder().stream(id), &tx_src);

    session.detachStream(id);
    EXPECT_EQ(session.encoder().stream(id), nullptr);
}

TEST(MuxRemoteSession, AttachStreamDataRoundtrip)
{
    SessionPair pair;
    remote::RemoteSession session_a{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    const uint8_t tx_data[] = {0xDE, 0xAD, 0xBE, 0xEF};
    data::MemorySource tx_src{tx_data, sizeof(tx_data)};
    uint8_t rx_buf[64] = {};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};

    uint8_t id = session_a.attachStream(&tx_src, &rx_sink);

    auto* server_rx = pair.dec_b.createStream(id, 512);
    ASSERT_NE(server_rx, nullptr);

    pumpValue(pair.enc_a);
    pair.pump();

    auto peeked = server_rx->peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked.value().size, sizeof(tx_data));
    EXPECT_EQ(::memcmp(peeked.value().data, tx_data, sizeof(tx_data)), 0);

    const uint8_t reply[] = {0xCA, 0xFE};
    (void)pair.enc_b.writeFrame(frame::Kind::Data, id, {reply, sizeof(reply)});
    pair.pump();

    EXPECT_EQ(rx_buf[0], 0xCA);
    EXPECT_EQ(rx_buf[1], 0xFE);

    session_a.detachStream(id);
}

// ---- RemoteSession stream_id quarantine (host-timeout resync) -------------
//
// A peer that captures a Request's seq/b3 but withholds its Response,
// standing in for a device that is still mid-transfer when the host gives up
// waiting (spec/design/remote.md §timeout / resync). sendPendingResponse()
// releases it later on demand so tests can control exactly when the
// "delayed terminal frame" arrives.
struct DelayedResponsePeer {
    data::MuxFrameEncoder* enc = nullptr;
    bool captured              = false;
    uint8_t seq                = 0;

    static void onFrame(void* ctx, const frame::View& view)
    {
        auto* p = static_cast<DelayedResponsePeer*>(ctx);
        if (view.kind == frame::Kind::Request) {
            p->captured = true;
            p->seq      = view.b3;
        }
    }

    void sendPendingResponse()
    {
        const uint8_t payload[] = {0x00};
        (void)enc->writeFrame(frame::Kind::Response, seq, {payload, sizeof(payload)});
    }
};

// Answers the current Request normally, but first (once) replays a stale
// Response for an earlier, already-quarantined seq — reproducing the
// "mismatched frame observed while awaitResponse() is waiting on a *later*
// request" release path.
struct StaleThenCurrentResponsePeer {
    data::MuxFrameEncoder* enc = nullptr;
    bool has_stale             = false;
    uint8_t stale_seq          = 0;

    void queueStale(uint8_t seq)
    {
        has_stale = true;
        stale_seq = seq;
    }

    static void onFrame(void* ctx, const frame::View& view)
    {
        auto* p = static_cast<StaleThenCurrentResponsePeer*>(ctx);
        if (view.kind != frame::Kind::Request) {
            return;
        }
        if (p->has_stale) {
            const uint8_t stale_payload[] = {0x01};
            (void)p->enc->writeFrame(frame::Kind::Response, p->stale_seq, {stale_payload, sizeof(stale_payload)});
            p->has_stale = false;
        }
        const uint8_t resp[] = {0x02};
        (void)p->enc->writeFrame(frame::Kind::Response, view.b3, {resp, sizeof(resp)});
    }
};

// Answers every normal Request immediately (same seq echoed back), but
// never answers a NORESP request (bit7 of B3 set) — matching the real
// protocol contract for requestNoResponse() (spec/design/remote.md
// "NORESP request").
struct NorespAwareEchoPeer {
    data::MuxFrameEncoder* enc = nullptr;

    static void onFrame(void* ctx, const frame::View& view)
    {
        auto* p = static_cast<NorespAwareEchoPeer*>(ctx);
        if (view.kind != frame::Kind::Request || (view.b3 & 0x80) != 0) {
            return;
        }
        const uint8_t resp[] = {0x00};
        (void)p->enc->writeFrame(frame::Kind::Response, view.b3, {resp, sizeof(resp)});
    }
};

// A Source whose peek()/advance() always fail. Used to force a pumpWire()
// error strictly after a Request has already been enqueued/flushed to a
// separate, real TX sink — reproducing the "post-enqueue, non-timeout
// pump error" case without needing a peer at all.
class AlwaysFailingSource : public data::Source {
public:
    result_t<data::ConstDataSpan> peek(size_t) override
    {
        return m5::stl::make_unexpected(error::error_t::IO_ERROR);
    }
    result_t<void> advance(size_t) override
    {
        return m5::stl::make_unexpected(error::error_t::IO_ERROR);
    }
    bool eof() const override
    {
        return false;
    }
};

class AlwaysFailingSink : public data::Sink {
public:
    result_t<data::DataSpan> reserve(size_t) override
    {
        return m5::stl::make_unexpected(error::error_t::IO_ERROR);
    }
    result_t<void> commit(size_t) override
    {
        return m5::stl::make_unexpected(error::error_t::IO_ERROR);
    }
    bool closed() const override
    {
        return false;
    }
};

static void setPairPeerPoll(SessionPair& pair, remote::RemoteSession& session)
{
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            p->pump();
        },
        &pair);
}

TEST(MuxRemoteSession, TxDrainHardErrorIsReturnedBeforeResponseTimeout)
{
    SessionPair pair;
    AlwaysFailingSink failing_tx;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), failing_tx};
    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 1000;
    session.setConfig(cfg);

    const uint8_t script[] = {0x00};
    auto result            = session.request({script, sizeof(script)});
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::IO_ERROR);
    EXPECT_TRUE(session.lastRequestEnqueued());
}

TEST(MuxRemoteSession, TimedOutStreamIsNotImmediatelyReused)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);

    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    EXPECT_EQ(timed_out.error(), error::error_t::TIMEOUT_ERROR);
    ASSERT_TRUE(peer.captured);
    session.quarantineStream(id0, seq0);

    // The quarantined id must not come back out of allocateStreamId() while
    // its release condition is still unmet.
    const uint8_t next = session.attachStream(nullptr, nullptr);
    ASSERT_NE(next, 0xFF);
    EXPECT_NE(next, id0);
    session.detachStream(next);
}

TEST(MuxRemoteSession, DelayedResponseObservedViaPollReleasesQuarantineForReuse)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // Fill the rest of the pool so id0 is the only slot that a subsequent
    // allocateStreamId() could hand out once released.
    std::array<uint8_t, remote::RemoteSession::kMaxStreams> filled{};
    size_t filled_count = 0;
    for (;;) {
        const uint8_t id = session.attachStream(nullptr, nullptr);
        if (id == 0xFF) {
            break;
        }
        filled[filled_count++] = id;
    }
    EXPECT_EQ(session.attachStream(nullptr, nullptr), 0xFF);

    // The delayed terminal Response arrives and is observed purely through
    // poll() — no awaitResponse() is pending at this point.
    peer.sendPendingResponse();
    auto polled = session.poll();
    ASSERT_TRUE(polled.has_value());

    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);

    for (size_t i = 0; i < filled_count; ++i) {
        session.detachStream(filled[i]);
    }
}

TEST(MuxRemoteSession, MismatchedFrameDuringAwaitResponseReleasesQuarantine)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer stall_peer;
    stall_peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &stall_peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // The next request's peer replays the stale Response for the timed-out
    // seq before answering the new one, so awaitResponse() must observe the
    // mismatch (b3 != its own awaiting seq) and still release id0.
    StaleThenCurrentResponsePeer peer2;
    peer2.enc = &pair.enc_b;
    peer2.queueStale(stall_peer.seq);
    pair.dec_b.setFrameHandler(&StaleThenCurrentResponsePeer::onFrame, &peer2);

    cfg.response_timeout_ms = 2000;
    session.setConfig(cfg);
    const uint8_t script2[] = {0x01};
    auto ok                 = session.request({script2, sizeof(script2)});
    ASSERT_TRUE(ok.has_value()) << "err=" << error::toString(ok.error());

    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);
}

TEST(MuxRemoteSession, ShortQuarantineTimerExpiresWithoutAnyResponse)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                 = session.getConfig();
    cfg.response_timeout_ms  = 5;
    cfg.stream_quarantine_ms = 5;  // shortened insurance timer
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // No Response ever arrives for this seq — only the insurance timer can
    // release the entry.
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);
}

TEST(MuxRemoteSession, AllStreamsQuarantinedExhaustsAttachPool)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t script[] = {0x00};
    for (uint8_t i = 0; i < remote::RemoteSession::kMaxStreams; ++i) {
        const uint8_t id = session.attachStream(nullptr, nullptr);
        ASSERT_EQ(id, i);
        uint8_t seq    = 0xFF;
        auto timed_out = session.request({script, sizeof(script)}, &seq);
        ASSERT_FALSE(timed_out.has_value());
        session.quarantineStream(id, seq);
    }

    EXPECT_EQ(session.attachStream(nullptr, nullptr), 0xFF);
}

TEST(MuxRemoteSession, QuarantinedStreamDataFrameDoesNotLeakIntoNewSink)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    uint8_t rx_buf[64] = {};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    const uint8_t id1 = session.attachStream(nullptr, &rx_sink);
    ASSERT_EQ(id1, 1u);

    // Stray Data for the still-quarantined id must not surface anywhere —
    // it targets a stream whose Sink was cleared by quarantineStream(), so
    // the decoder has to drop it (mux.inl deliverData() null-Sink path).
    const uint8_t stray[] = {0xEE, 0xEE};
    (void)pair.enc_b.writeFrame(frame::Kind::Data, id0, {stray, sizeof(stray)});

    // Legitimate Data for the new transfer's id, in the same pump batch.
    const uint8_t good[] = {0x01, 0x02};
    (void)pair.enc_b.writeFrame(frame::Kind::Data, id1, {good, sizeof(good)});

    pair.pump();

    EXPECT_EQ(rx_buf[0], 0x01);
    EXPECT_EQ(rx_buf[1], 0x02);
    EXPECT_EQ(rx_buf[2], 0x00);  // untouched — the stray Data never reached this sink
    session.detachStream(id1);
}

TEST(MuxRemoteSession, HelloClearsAllQuarantine)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // Switch the peer to answer HelloReq so hello() can succeed.
    pair.dec_b.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* enc = static_cast<data::MuxFrameEncoder*>(ctx);
            if (view.kind == frame::Kind::HelloReq) {
                uint8_t caps[] = {remote::kProtocolVersion,
                                  remote::kHelloFlagWaitAndOutcome,
                                  0,
                                  6,
                                  remote::kHelloExtensionWaitAndOutcome,
                                  4,
                                  0xe8,
                                  3,
                                  0,
                                  0};
                (void)enc->writeFrame(frame::Kind::HelloResp, view.b3, {caps, sizeof(caps)});
            }
        },
        &pair.enc_b);

    cfg.response_timeout_ms = 2000;
    session.setConfig(cfg);
    auto hr = session.hello();
    ASSERT_TRUE(hr.has_value()) << "err=" << error::toString(hr.error());

    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);
}

TEST(MuxRemoteSession, ResetDoesNotClearQuarantine)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // reset() is fire-and-forget: the host never waits for the device's
    // reset Response, so a successful send proves nothing about whether
    // the device has stopped the old transfer (spec/design/remote.md
    // §timeout / resync, item 3). Only a terminal-frame match, the
    // insurance timer, or hello() may release the entry.
    cfg.response_timeout_ms = 2000;
    session.setConfig(cfg);
    auto reset_result = session.reset();
    ASSERT_TRUE(reset_result.has_value()) << "err=" << error::toString(reset_result.error());

    const uint8_t next = session.attachStream(nullptr, nullptr);
    ASSERT_NE(next, 0xFF);
    EXPECT_NE(next, id0);
    session.detachStream(next);
}

TEST(MuxRemoteSession, StaleDataRefreshesQuarantineInactivityTimer)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    // Margins are deliberately wide (50ms refresh vs 250ms window): a loaded
    // CI host can stall this thread for tens of ms, which must not read as
    // "the producer went quiet".
    cfg.stream_quarantine_ms = 250;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // Keep delivering stray Data for the quarantined id across more wall
    // time than one insurance-timer window (8 * 50ms > 250ms). Each arrival
    // must reset the "last activity seen" clock via the stale-Data observer
    // — mirroring the server's own inactivity semantics
    // (Config::stream_quarantine_ms) instead of expiring on a fixed
    // deadline.
    const uint8_t stray[] = {0xEE};
    for (int i = 0; i < 8; ++i) {
        (void)pair.enc_b.writeFrame(frame::Kind::Data, id0, {stray, sizeof(stray)});
        pair.pump();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const uint8_t still_quarantined = session.attachStream(nullptr, nullptr);
    ASSERT_NE(still_quarantined, 0xFF);
    EXPECT_NE(still_quarantined, id0);
    session.detachStream(still_quarantined);

    // Once the stray Data stops, the insurance timer runs its course from
    // its last refresh.
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);
}

TEST(MuxRemoteSession, StaleDataRefreshesQuarantineForRxBearingStream)
{
    // Same as above but the quarantined stream HAD an rx Sink (the common
    // shape for the contamination hazard): after quarantineStream() the
    // decoder stream stays `active` with its direct Sink cleared, which is
    // a different deliverData() branch than the never-had-a-Sink case — it
    // must feed the inactivity timer all the same.
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    // Same wide margins as the tx-only variant above (load tolerance).
    cfg.stream_quarantine_ms = 250;
    session.setConfig(cfg);

    uint8_t rx_buf[32];
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    const uint8_t id0 = session.attachStream(nullptr, &rx_sink);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    const uint8_t stray[] = {0xEE};
    for (int i = 0; i < 8; ++i) {
        (void)pair.enc_b.writeFrame(frame::Kind::Data, id0, {stray, sizeof(stray)});
        pair.pump();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const uint8_t still_quarantined = session.attachStream(nullptr, nullptr);
    ASSERT_NE(still_quarantined, 0xFF);
    EXPECT_NE(still_quarantined, id0);
    session.detachStream(still_quarantined);

    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);
}

// Calls remoteTransferWire() directly (the actual production integration
// branch every Bus_remote::transfer()/write()/read() runs through) instead
// of manually invoking quarantineStream() the way the RemoteSession-level
// quarantine tests do. Reverting remote_transfer.inl's quarantine-vs-detach
// decision to an unconditional detach would leave those tests green, but
// must fail this one.
TEST(RemoteTransferWire, TimedOutRequestAutoQuarantinesStreamIdThroughProductionPath)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    // Captures the Request but never answers it — the peer's device-side
    // processing is still "in flight" from the host's point of view.
    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    uint8_t tx[]  = {0x01, 0x02, 0x03};
    uint8_t rx[4] = {};
    data::MemorySource src{tx, sizeof(tx)};
    data::MemorySink dst{rx, sizeof(rx)};

    auto r = remote::remoteTransferWire(&session, types::bus_kind_t::UART, 0, {}, {}, &src, sizeof(tx), &dst,
                                        sizeof(rx), cfg.response_timeout_ms);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::TIMEOUT_ERROR);
    ASSERT_TRUE(peer.captured);

    // remoteTransferWire() attached stream_id 0 (fresh session) and must
    // have quarantined it on this timeout, not freed it for immediate
    // reuse.
    const uint8_t next = session.attachStream(nullptr, nullptr);
    ASSERT_NE(next, 0xFF);
    EXPECT_NE(next, 0u);
    session.detachStream(next);
}

TEST(MuxRemoteSession, SeqWrapDuringQuarantineDoesNotMisreleaseIt)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    ASSERT_EQ(seq0, 0u);  // first seq issued by a fresh session
    session.quarantineStream(id0, seq0);

    // Switch to a peer that answers normal requests immediately (echoing
    // their seq) but stays silent for NORESP ones, matching the protocol.
    NorespAwareEchoPeer echo_peer;
    echo_peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&NorespAwareEchoPeer::onFrame, &echo_peer);
    cfg.response_timeout_ms = 2000;
    session.setConfig(cfg);

    // Cycle the seq counter across the full 7 bit space (128 values) via
    // NORESP requests. Without nextSeq() skipping the quarantined seq
    // the 128th call here would land back on seq 0 — id0's own
    // quarantined seq — and a later unrelated Response for that reused seq
    // would incorrectly release id0's quarantine.
    const uint8_t norresp_script[] = {0x01};
    for (int i = 0; i < 127; ++i) {
        auto r = session.requestNoResponse({norresp_script, sizeof(norresp_script)});
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error()) << " i=" << i;
    }

    // This normal request must NOT have been assigned seq 0 (skipped
    // because it is still quarantined), and its Response must not release
    // id0's entry.
    const uint8_t script2[] = {0x02};
    uint8_t seq1            = 0xFF;
    auto ok                 = session.request({script2, sizeof(script2)}, &seq1);
    ASSERT_TRUE(ok.has_value()) << "err=" << error::toString(ok.error());
    EXPECT_NE(seq1, 0u);

    const uint8_t next = session.attachStream(nullptr, nullptr);
    ASSERT_NE(next, 0xFF);
    EXPECT_NE(next, id0);
    session.detachStream(next);
}

TEST(MuxRemoteSession, NonTimeoutPumpErrorAfterEnqueueAlsoQuarantines)
{
    SessionPair pair;
    AlwaysFailingSource failing_rx;
    // wire_tx is a real, working sink (pair.wire_ab.sink()) so writeFrame()
    // + flushTx() genuinely enqueue and drain the Request before the
    // always-failing RX source is ever touched — reproducing "the Request
    // left the host, but the failure that follows has nothing to do with a
    // response timeout", the simplest peer-free form of this case.
    remote::RemoteSession session{pair.enc_a, pair.dec_a, failing_rx, pair.wire_ab.sink()};

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);

    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto req               = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(req.has_value());
    EXPECT_NE(req.error(), error::error_t::TIMEOUT_ERROR);
    ASSERT_TRUE(session.lastRequestEnqueued());

    session.quarantineStream(id0, seq0);
    const uint8_t next = session.attachStream(nullptr, nullptr);
    ASSERT_NE(next, 0xFF);
    EXPECT_NE(next, id0);
    session.detachStream(next);
}

struct CreditFlowPair {
    mem::Allocator alloc_a;
    mem::Allocator alloc_b;
    uint8_t wire_ab_buf[8192], wire_ba_buf[8192];
    data::RingFIFO wire_ab, wire_ba;
    data::MuxFrameEncoder enc_a{alloc_a}, enc_b{alloc_b};
    data::MuxFrameDecoder dec_a{alloc_a}, dec_b{alloc_b};

    CreditFlowPair()
    {
        wire_ab.setBuf(wire_ab_buf, sizeof(wire_ab_buf));
        wire_ba.setBuf(wire_ba_buf, sizeof(wire_ba_buf));
    }
};

TEST(MuxRemoteCreditFlow, SenderStopsAtCreditAndResumesAfterBlockConsumption)
{
    CreditFlowPair pair;
    constexpr size_t target_credit = 3;
    std::array<void*, mem::Allocator::tempBlockCount()> held{};
    for (size_t i = 0; i < mem::Allocator::tempBlockCount() - target_credit; ++i) {
        held[i] = pair.alloc_b.allocate(frame::kMaxFrameSize, mem::usage_t::Temp);
        ASSERT_NE(held[i], nullptr);
    }

    std::array<uint8_t, frame::kMaxDataPayload * 5> raw{};
    for (size_t i = 0; i < raw.size(); ++i) {
        raw[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource tx_src{raw.data(), raw.size()};
    auto* rx_src = pair.dec_b.createBlockStream(0);
    ASSERT_NE(rx_src, nullptr);
    auto* rx_blocks = static_cast<data::BlockSource*>(rx_src);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    auto initial_poll = session.poll();
    ASSERT_TRUE(initial_poll.has_value());
    EXPECT_TRUE(pair.enc_a.creditGated());
    EXPECT_EQ(pair.enc_a.remoteCredit(), target_credit);

    ASSERT_TRUE(pair.enc_a.attach(0, tx_src));
    for (int i = 0; i < 8; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value());
    }
    EXPECT_EQ(pair.enc_a.remoteCredit(), 0u);
    EXPECT_EQ(rx_blocks->blockCount(), target_credit);
    EXPECT_FALSE(tx_src.eof());

    auto first = rx_src->peek(frame::kMaxDataPayload);
    ASSERT_TRUE(first.has_value());
    ASSERT_EQ(first.value().size, frame::kMaxDataPayload);
    ASSERT_TRUE(rx_src->advance(first.value().size).has_value());
    EXPECT_EQ(rx_blocks->blockCount(), target_credit - 1);

    for (int i = 0; i < 8; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value());
    }
    EXPECT_EQ(rx_blocks->blockCount(), target_credit);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 0u);
    EXPECT_FALSE(tx_src.eof());

    pair.enc_a.releaseAll();
    pair.dec_b.releaseAll();
    for (void* p : held) {
        if (p != nullptr) {
            pair.alloc_b.deallocate(p);
        }
    }
}

TEST(MuxRemoteCreditFlow, CreditResentAfterTempReleaseEvenWhenAbsoluteValueIsUnchanged)
{
    CreditFlowPair pair;
    remote::detail::CreditNotifier credit_b;

    struct CreditHandler {
        static void onFrame(void* ctx, const frame::View& view)
        {
            if (view.kind == frame::Kind::Credit) {
                static_cast<data::MuxFrameEncoder*>(ctx)->updateRemoteCredit(view.b3);
            }
        }
    };
    pair.dec_a.setFrameHandler(&CreditHandler::onFrame, &pair.enc_a);

    auto* rx_src = pair.dec_b.createBlockStream(0);
    ASSERT_NE(rx_src, nullptr);
    auto* rx_blocks = static_cast<data::BlockSource*>(rx_src);

    credit_b.pump(pair.enc_b, pair.dec_b);
    SessionPair::transfer(pair.enc_b.output(), pair.wire_ba.sink());
    EXPECT_EQ(pumpValue(pair.dec_a, pair.wire_ba.source()), 1u);
    ASSERT_TRUE(pair.enc_a.creditGated());
    const uint8_t advertised = pair.enc_a.remoteCredit();
    ASSERT_GT(advertised, 0u);

    constexpr size_t kCycles = 48;
    std::array<uint8_t, frame::kMaxDataPayload * kCycles> raw{};
    for (size_t i = 0; i < raw.size(); ++i) {
        raw[i] = static_cast<uint8_t>(i & 0xFF);
    }

    size_t consumed            = 0;
    size_t last_release_count  = pair.alloc_b.tempReleaseCount();
    size_t restored_credit_sum = 0;
    for (size_t cycle = 0; cycle < kCycles; ++cycle) {
        // Attach exactly one frame's worth per cycle: pump() batches until
        // its source runs dry, and this test needs the one-frame-per-cycle
        // cadence to sample the notifier when the absolute value recycles.
        data::MemorySource tx_src{raw.data() + cycle * frame::kMaxDataPayload, frame::kMaxDataPayload};
        ASSERT_TRUE(pair.enc_a.attach(0, tx_src));
        ASSERT_EQ(pair.enc_a.remoteCredit(), advertised) << "cycle=" << cycle;
        EXPECT_EQ(pumpValue(pair.enc_a), 1u) << "cycle=" << cycle;
        SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());
        EXPECT_EQ(pumpValue(pair.dec_b, pair.wire_ab.source()), 1u) << "cycle=" << cycle;
        ASSERT_EQ(rx_blocks->blockCount(), 1u) << "cycle=" << cycle;

        auto p = rx_src->peek(frame::kMaxDataPayload);
        ASSERT_TRUE(p.has_value()) << "cycle=" << cycle;
        ASSERT_GT(p.value().size, 0u) << "cycle=" << cycle;
        consumed += p.value().size;
        ASSERT_TRUE(rx_src->advance(p.value().size).has_value()) << "cycle=" << cycle;
        ASSERT_EQ(rx_blocks->blockCount(), 0u) << "cycle=" << cycle;
        ASSERT_GT(pair.alloc_b.tempReleaseCount(), last_release_count) << "cycle=" << cycle;
        last_release_count = pair.alloc_b.tempReleaseCount();

        credit_b.pump(pair.enc_b, pair.dec_b);
        SessionPair::transfer(pair.enc_b.output(), pair.wire_ba.sink());
        EXPECT_EQ(pumpValue(pair.dec_a, pair.wire_ba.source()), 1u) << "cycle=" << cycle;
        EXPECT_EQ(pair.enc_a.remoteCredit(), advertised) << "cycle=" << cycle;
        restored_credit_sum += pair.enc_a.remoteCredit();
    }

    EXPECT_EQ(consumed, raw.size());
    EXPECT_EQ(restored_credit_sum, static_cast<size_t>(advertised) * kCycles);

    pair.enc_a.releaseAll();
    pair.enc_b.releaseAll();
    pair.dec_b.releaseAll();
}

// Regression: the advertised credit must not exceed the block-stream
// queue capacity (BlockSource::kMaxBlocks = 32, matching the default
// 32-block temp pool).
TEST(MuxRemoteCreditFlow, AdvertisedCreditCappedByBlockStreamSlots)
{
    CreditFlowPair pair;
    ASSERT_EQ(mem::Allocator::tempBlockCount(), data::BlockSource::kMaxBlocks);

    std::array<uint8_t, frame::kMaxDataPayload*(data::BlockSource::kMaxBlocks + 8)> raw{};
    for (size_t i = 0; i < raw.size(); ++i) {
        raw[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource tx_src{raw.data(), raw.size()};
    auto* rx_src = pair.dec_b.createBlockStream(0);
    ASSERT_NE(rx_src, nullptr);
    auto* rx_blocks = static_cast<data::BlockSource*>(rx_src);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    auto initial_poll = session.poll();
    ASSERT_TRUE(initial_poll.has_value());
    EXPECT_TRUE(pair.enc_a.creditGated());
    EXPECT_EQ(pair.enc_a.remoteCredit(), data::BlockSource::kMaxBlocks);

    // Without consumption the receiver queues at most kMaxBlocks frames.
    ASSERT_TRUE(pair.enc_a.attach(0, tx_src));
    for (int i = 0; i < 24; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value());
    }
    EXPECT_EQ(rx_blocks->blockCount(), data::BlockSource::kMaxBlocks);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 0u);
    EXPECT_FALSE(tx_src.eof());

    // Consuming everything recovers credit and lets the transfer finish.
    size_t consumed = 0;
    for (int i = 0; i < 200 && (consumed < raw.size() || !tx_src.eof()); ++i) {
        auto p = rx_src->peek(frame::kMaxDataPayload);
        if (p.has_value() && p.value().size > 0) {
            consumed += p.value().size;
            ASSERT_TRUE(rx_src->advance(p.value().size).has_value());
        }
        auto r = session.poll();
        ASSERT_TRUE(r.has_value());
    }
    EXPECT_EQ(consumed, raw.size());
    EXPECT_TRUE(tx_src.eof());

    pair.enc_a.releaseAll();
    pair.dec_b.releaseAll();
}

size_t g_credit_exhaust_fallback_allocs = 0;
size_t g_credit_exhaust_fallback_frees  = 0;

void* creditExhaustFallbackMalloc(size_t size, mem::usage_t)
{
    ++g_credit_exhaust_fallback_allocs;
    return std::malloc(size);
}

void creditExhaustFallbackFree(void* ptr)
{
    if (ptr != nullptr) {
        ++g_credit_exhaust_fallback_frees;
    }
    std::free(ptr);
}

TEST(MuxRemoteCreditFlow, Full32BlockStreamLetsOtherStreamWaitAndControlResponseFallbackToHeap)
{
    g_credit_exhaust_fallback_allocs = 0;
    g_credit_exhaust_fallback_frees  = 0;

    mem::Allocator alloc_a;
    mem::Allocator alloc_b{mem::FallbackOps{creditExhaustFallbackMalloc, creditExhaustFallbackFree}};
    ASSERT_EQ(data::BlockSource::kMaxBlocks, 32u);
    ASSERT_EQ(mem::Allocator::tempBlockCount(), data::BlockSource::kMaxBlocks);

    uint8_t wire_ab_buf[8192], wire_ba_buf[8192];
    data::RingFIFO wire_ab, wire_ba;
    wire_ab.setBuf(wire_ab_buf, sizeof(wire_ab_buf));
    wire_ba.setBuf(wire_ba_buf, sizeof(wire_ba_buf));
    data::MuxFrameEncoder enc_a{alloc_a}, enc_b{alloc_b};
    data::MuxFrameDecoder dec_a{alloc_a}, dec_b{alloc_b};

    auto* rx_src_0 = dec_b.createBlockStream(0);
    auto* rx_src_1 = dec_b.createBlockStream(1);
    ASSERT_NE(rx_src_0, nullptr);
    ASSERT_NE(rx_src_1, nullptr);
    auto* rx_blocks_0 = static_cast<data::BlockSource*>(rx_src_0);
    auto* rx_blocks_1 = static_cast<data::BlockSource*>(rx_src_1);

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}, remote::Server::Config{}, alloc_b};
    PatternI2CBus i2c_bus{0, remote::kMaxTransferRx};
    i2c::MasterAccessor i2c_acc{i2c_bus, i2c::MasterAccessConfig{}};
    auto reg = server.registerI2C(0, i2c_acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    remote::RemoteServerHandler handler;
    handler.server = &server;
    remote::RemoteSession session{enc_a, dec_a, wire_ba.source(), wire_ab.sink()};
    remote::RemoteServerAdapter adapter{enc_b, dec_b, wire_ab.source(), wire_ba.sink()};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    auto initial_poll = session.poll();
    ASSERT_TRUE(initial_poll.has_value()) << "err=" << error::toString(initial_poll.error());
    EXPECT_TRUE(enc_a.creditGated());
    EXPECT_EQ(enc_a.remoteCredit(), 32u);
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, 0u);

    // 1. Stream 0 consumes all 32 blocks of the 8 KiB temp pool.
    std::array<uint8_t, frame::kMaxDataPayload * data::BlockSource::kMaxBlocks> raw_0{};
    for (size_t i = 0; i < raw_0.size(); ++i) {
        raw_0[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource tx_src_0{raw_0.data(), raw_0.size()};
    ASSERT_TRUE(enc_a.attach(0, tx_src_0));
    for (int i = 0; i < 8; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    }
    EXPECT_TRUE(tx_src_0.eof());
    EXPECT_EQ(rx_blocks_0->blockCount(), 32u);
    EXPECT_EQ(alloc_b.usedBlocks(), 32u);
    EXPECT_EQ(alloc_b.freeTempBlocks(), 0u);
    EXPECT_EQ(enc_a.remoteCredit(), 0u);
    // Advertising Credit(0) while all 32 pool blocks were held used the heap fallback and freed it.
    EXPECT_GT(g_credit_exhaust_fallback_allocs, 0u);
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, g_credit_exhaust_fallback_frees);

    // 2. Another stream (stream 1) waits at credit 0 without advancing or using heap fallback.
    std::array<uint8_t, frame::kMaxDataPayload * 2> raw_1{};
    for (size_t i = 0; i < raw_1.size(); ++i) {
        raw_1[i] = static_cast<uint8_t>((0xA0 + i) & 0xFF);
    }
    data::MemorySource tx_src_1{raw_1.data(), raw_1.size()};
    ASSERT_TRUE(enc_a.attach(1, tx_src_1));
    const size_t fallback_before_wait = g_credit_exhaust_fallback_allocs;
    for (int i = 0; i < 4; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    }
    EXPECT_EQ(enc_a.remoteCredit(), 0u);
    EXPECT_EQ(rx_blocks_1->blockCount(), 0u);
    EXPECT_FALSE(tx_src_1.eof());
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, fallback_before_wait);

    // 3. While all 32 pool blocks remain occupied by stream 0, control (Ping/Pong, Hello)
    // and request/response (including runner TempBuffer store) succeed via heap fallback.
    const size_t fallback_before_rpc = g_credit_exhaust_fallback_allocs;
    auto ping_res                    = session.ping();
    ASSERT_TRUE(ping_res.has_value()) << "err=" << error::toString(ping_res.error());

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script_sink{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder bc_enc{script_sink};
    const uint8_t i2c_tx[] = {0x11, 0x22};
    auto enc_r             = bc_enc.busWait(types::bus_kind_t::I2C, 0, bus::WaitFor::ms(100));
    if (enc_r.has_value()) {
        enc_r = bc_enc.transfer(0, i2c::TransferDesc{}, {i2c_tx, sizeof(i2c_tx)}, 4, remote::kDefaultStoreId);
    }
    if (enc_r.has_value()) {
        enc_r = bc_enc.end();
    }
    ASSERT_TRUE(enc_r.has_value()) << "err=" << error::toString(enc_r.error());

    auto req_res = session.request({script_buf, script_sink.written()});
    ASSERT_TRUE(req_res.has_value()) << "err=" << error::toString(req_res.error());
    auto chk_res = session.checkResponse();
    ASSERT_TRUE(chk_res.has_value()) << "err=" << error::toString(chk_res.error());
    server.runner().clearStored();

    EXPECT_GT(g_credit_exhaust_fallback_allocs, fallback_before_rpc);
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, g_credit_exhaust_fallback_frees);
    EXPECT_EQ(rx_blocks_0->blockCount(), 32u);
    EXPECT_EQ(alloc_b.freeTempBlocks(), 0u);
    EXPECT_EQ(rx_blocks_1->blockCount(), 0u);

    // 4. Releasing blocks from stream 0 restores credit and lets stream 1 complete from the pool.
    for (int i = 0; i < 2; ++i) {
        auto p = rx_src_0->peek(frame::kMaxDataPayload);
        ASSERT_TRUE(p.has_value()) << "err=" << error::toString(p.error());
        ASSERT_EQ(p.value().size, frame::kMaxDataPayload);
        ASSERT_TRUE(rx_src_0->advance(p.value().size).has_value());
    }
    EXPECT_EQ(rx_blocks_0->blockCount(), 30u);
    EXPECT_EQ(alloc_b.freeTempBlocks(), 2u);

    for (int i = 0; i < 8; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    }
    EXPECT_TRUE(tx_src_1.eof());
    EXPECT_EQ(rx_blocks_1->blockCount(), 2u);
    EXPECT_EQ(alloc_b.usedBlocks(), 32u);
    EXPECT_EQ(alloc_b.freeTempBlocks(), 0u);
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, g_credit_exhaust_fallback_frees);

    enc_a.releaseAll();
    enc_b.releaseAll();
    dec_a.releaseAll();
    dec_b.releaseAll();
    EXPECT_EQ(alloc_b.usedBlocks(), 0u);
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, g_credit_exhaust_fallback_frees);
}

// ============================================================================
// E2E: Bus_remote stream transfer over virtual wire
//
// Server side uses a simple frame handler that processes Request frames
// by running the bytecode and pumping data streams manually. This avoids
// the complexity of RemoteServerAdapter and focuses on testing the
// attachStream + BusStreamTransfer data path.
// ============================================================================

struct E2EServer;

static E2EServer* g_active_e2e_server = nullptr;

struct E2EServer {
    data::MuxFrameEncoder* enc = nullptr;
    data::MuxFrameDecoder* dec = nullptr;
    PatternI2CBus i2c_bus{0, remote::kMaxTransferRx};
    i2c::MasterAccessor i2c_acc{i2c_bus, i2c::MasterAccessConfig{}};
    SplitRxSPIBus spi_bus{remote::kMaxTransferRx};
    spi::MasterAccessor spi_acc{spi_bus, spi::MasterAccessConfig{}};
    bytecode::BytecodeRunner runner{mem::defaultAllocator()};

    struct PendingTransfer {
        bool active           = false;
        uint8_t seq           = 0;
        error::error_t status = error::error_t::OK;
        bytecode::BytecodeRunner::StreamTransferDesc desc{};
        data::Source* rx_src = nullptr;
        size_t tx_consumed   = 0;
    };

    PendingTransfer pending;

    E2EServer(data::MuxFrameEncoder& e, data::MuxFrameDecoder& d) : enc{&e}, dec{&d}
    {
        g_active_e2e_server = this;
        (void)runner.registerI2C(0, i2c_acc);
        (void)runner.registerSPI(0, spi_acc);
        runner.setStreamTransferHandler(onStreamTransfer, this);

        dec->setFrameHandler(
            [](void* ctx, const frame::View& view) {
                auto* s = static_cast<E2EServer*>(ctx);
                if (view.kind == frame::Kind::Request) {
                    s->handleRequest(view.b3, view.payload);
                }
            },
            this);
    }

    ~E2EServer()
    {
        if (g_active_e2e_server == this) {
            g_active_e2e_server = nullptr;
        }
    }

    void handleRequest(uint8_t seq, data::ConstDataSpan payload)
    {
        auto status = runner.run(payload);

        auto err = status.has_value() ? error::error_t::OK : status.error();
        if (pending.active) {
            pending.seq    = seq;
            pending.status = err;
            if (error::isError(err)) {
                completePending();
            }
            return;
        }
        writeResponse(seq, err);
    }

    void processPending()
    {
        if (!pending.active || error::isError(pending.status)) {
            return;
        }

        while (pending.tx_consumed < pending.desc.tx_len && pending.rx_src != nullptr) {
            const size_t remaining = static_cast<size_t>(pending.desc.tx_len) - pending.tx_consumed;
            auto p                 = pending.rx_src->peek(remaining);
            if (!p.has_value() || p.value().size == 0) {
                return;
            }

            const size_t n = p.value().size;
            writeEcho(p.value(), n);
            (void)pending.rx_src->advance(n);
            pending.tx_consumed += n;
        }

        if (pending.tx_consumed >= pending.desc.tx_len) {
            completePending();
        }
    }

    void writeResponse(uint8_t seq, error::error_t err)
    {
        // Mirror RemoteServerHandler: bit 7 of seq suppresses the Response.
        if ((seq & 0x80) != 0) {
            return;
        }
        uint8_t resp_buf[frame::kMaxPayload];
        data::MemorySink resp_sink(resp_buf, sizeof(resp_buf));
        (void)runner.writeResponse(resp_sink, err);
        (void)enc->writeFrame(frame::Kind::Response, seq, {resp_buf, resp_sink.written()});
    }

    void writeEcho(data::ConstDataSpan bytes, size_t n)
    {
        if (pending.desc.rx_len == 0) {
            return;
        }

        uint8_t echo[252];
        size_t echo_remaining =
            pending.desc.rx_len > pending.tx_consumed ? pending.desc.rx_len - pending.tx_consumed : 0;
        size_t echo_total  = n < echo_remaining ? n : echo_remaining;
        size_t echo_offset = 0;
        while (echo_offset < echo_total) {
            size_t echo_n = (echo_total - echo_offset) < sizeof(echo) ? (echo_total - echo_offset) : sizeof(echo);
            ::memcpy(echo, bytes.data + echo_offset, echo_n);
            for (size_t i = 0; i < echo_n; ++i) {
                echo[i] ^= 0xFF;
            }
            (void)enc->writeFrame(frame::Kind::Data, pending.desc.stream_id, {echo, echo_n});
            echo_offset += echo_n;
        }
    }

    void completePending()
    {
        if (!pending.active) {
            return;
        }
        dec->destroyStream(pending.desc.stream_id);
        writeResponse(pending.seq, pending.status);
        pending = PendingTransfer{};
    }

    static result_t<void> onStreamTransfer(void* ctx, const bytecode::BytecodeRunner::StreamTransferDesc& desc)
    {
        auto* s = static_cast<E2EServer*>(ctx);

        if (desc.tx_len > 0) {
            if (s->pending.active) {
                return m5::stl::make_unexpected(error::error_t::BUSY);
            }
            auto* rx_src = s->dec->createStream(desc.stream_id, 4096);
            if (rx_src == nullptr) {
                return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            s->pending.active = true;
            s->pending.desc   = desc;
            s->pending.rx_src = rx_src;
            return {};
        }

        if (desc.rx_len > 0 && desc.tx_len == 0) {
            uint8_t fill[252];
            size_t remaining = desc.rx_len;
            uint8_t val      = 0x42;
            while (remaining > 0) {
                size_t chunk = remaining < sizeof(fill) ? remaining : sizeof(fill);
                ::memset(fill, val++, chunk);
                (void)s->enc->writeFrame(frame::Kind::Data, desc.stream_id, {fill, chunk});
                remaining -= chunk;
            }
        }

        return {};
    }
};

// E2E with two threads: client and server each pump their own encoder/decoder.

struct TwoThreadWire {
    mem::Allocator& alloc = mem::defaultAllocator();
    uint8_t wire_ab_buf[8192], wire_ba_buf[8192];
    data::RingFIFO wire_ab, wire_ba;
    data::MuxFrameEncoder enc_a{alloc}, enc_b{alloc};
    data::MuxFrameDecoder dec_a{alloc}, dec_b{alloc};
    std::atomic<bool> server_running{true};

    TwoThreadWire()
    {
        wire_ab.setBuf(wire_ab_buf, sizeof(wire_ab_buf));
        wire_ba.setBuf(wire_ba_buf, sizeof(wire_ba_buf));
    }

    void clientPump()
    {
        pumpValue(enc_a);
        SessionPair::transfer(enc_a.output(), wire_ab.sink());
        pumpValue(dec_a, wire_ba.source());
    }

    void serverPump()
    {
        pumpValue(enc_b);
        SessionPair::transfer(enc_b.output(), wire_ba.sink());
        pumpValue(dec_b, wire_ab.source());
        if (g_active_e2e_server != nullptr) {
            g_active_e2e_server->processPending();
        }
    }
};

static void runServerLoop(TwoThreadWire* w)
{
    while (w->server_running.load(std::memory_order_acquire)) {
        w->serverPump();
        std::this_thread::yield();
    }
}

TEST(E2EStreamTransfer, I2CWriteOnly)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    const uint8_t tx_data[] = {0x10, 0x20, 0x30, 0x40, 0x50};
    data::MemorySource tx_src{tx_data, sizeof(tx_data)};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    auto r = transferI2cThroughAccessor(bus, cfg, desc, &tx_src, sizeof(tx_data), nullptr, 0);
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_TRUE(r.has_value()) << "transfer failed: " << error::toString(r.error());
    EXPECT_TRUE(tx_src.eof());
}

TEST(E2EStreamTransfer, OversizeAtomicTransferIsRejectedWithoutConsumingSource)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    std::array<uint8_t, 1000> tx_data;
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource tx_src{tx_data.data(), tx_data.size()};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    auto r = transferI2cThroughAccessor(bus, cfg, desc, &tx_src, tx_data.size(), nullptr, 0);
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::UNSUPPORTED);
    EXPECT_FALSE(tx_src.eof());
    EXPECT_EQ(server.i2c_bus.transfer_calls, 0u);
}

// Regression: repeated small stream transfers on one session must not exhaust
// a peer resource — a leak per transfer cycle surfaces as a late TIMEOUT after
// ~100 cycles (observed on hardware at ~230 KB cumulative with 2 KiB writes).
TEST(E2EStreamTransfer, RepeatedTransfersSoakDoesNotWedge)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    std::array<uint8_t, 64> tx_data;
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>(i & 0xFF);
    }
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};
    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    for (int cycle = 0; cycle < 100; ++cycle) {
        data::MemorySource tx_src{tx_data.data(), tx_data.size()};
        auto r = transferI2cThroughAccessor(bus, cfg, desc, &tx_src, tx_data.size(), nullptr, 0);
        if (!r.has_value()) {
            w.server_running.store(false, std::memory_order_release);
            srv.join();
            FAIL() << "transfer failed at cycle " << cycle << ": " << error::toString(r.error())
                   << " src_eof=" << tx_src.eof() << " credit_gated=" << w.enc_a.creditGated()
                   << " remote_credit=" << static_cast<int>(w.enc_a.remoteCredit());
        }
        EXPECT_TRUE(tx_src.eof()) << "cycle " << cycle;
    }
    w.server_running.store(false, std::memory_order_release);
    srv.join();
    EXPECT_EQ(server.i2c_bus.transfer_calls, 100u);
}

TEST(E2EStreamTransfer, I2CWriteReadEchoMatches)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    const uint8_t tx_data[] = {0x10, 0x20, 0x30, 0x40, 0x50};
    uint8_t rx_buf[sizeof(tx_data)]{};
    data::MemorySource tx_src{tx_data, sizeof(tx_data)};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    auto r = transferI2cThroughAccessor(bus, cfg, desc, &tx_src, sizeof(tx_data), &rx_sink, sizeof(rx_buf));
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_TRUE(r.has_value()) << "transfer failed: " << error::toString(r.error());
    EXPECT_TRUE(tx_src.eof());
    ASSERT_EQ(rx_sink.written(), sizeof(rx_buf));
    for (size_t i = 0; i < sizeof(tx_data); ++i) {
        EXPECT_EQ(rx_buf[i], static_cast<uint8_t>(i)) << "i=" << i;
    }
}

TEST(E2EStreamTransfer, I2CReadOnlyFillPattern)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    uint8_t rx_buf[200]{};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    auto r = transferI2cThroughAccessor(bus, cfg, desc, nullptr, 0, &rx_sink, sizeof(rx_buf));
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_TRUE(r.has_value()) << "transfer failed: " << error::toString(r.error());
    ASSERT_EQ(rx_sink.written(), sizeof(rx_buf));
    for (size_t i = 0; i < sizeof(rx_buf); ++i) {
        const uint8_t expected = static_cast<uint8_t>(i);
        EXPECT_EQ(rx_buf[i], expected) << "i=" << i;
    }
}

TEST(E2EStreamTransfer, MaximumPracticalBidirectionalAtomicTransferStaysSingle)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    std::array<uint8_t, remote::kMaxAtomicI2CTxBase> tx_data;
    std::array<uint8_t, remote::kMaxTransferRx> rx_buf{};
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource tx_src{tx_data.data(), tx_data.size()};
    data::MemorySink rx_sink{rx_buf.data(), rx_buf.size()};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    auto r = transferI2cThroughAccessor(bus, cfg, desc, &tx_src, tx_data.size(), &rx_sink, rx_buf.size());
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_TRUE(r.has_value()) << "transfer failed: " << error::toString(r.error());
    EXPECT_TRUE(tx_src.eof());
    ASSERT_EQ(rx_sink.written(), rx_buf.size());
    for (size_t i = 0; i < rx_buf.size(); ++i) {
        EXPECT_EQ(rx_buf[i], static_cast<uint8_t>(i & 0xFF)) << "i=" << i;
    }
    EXPECT_EQ(server.i2c_bus.transfer_calls, 1u);
}

TEST(E2EStreamTransfer, SPIFullDuplexEchoMatches)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    const uint8_t tx_data[] = {0xA5, 0x5A, 0x00, 0xFF, 0x11, 0x22, 0x33, 0x44,
                               0x55, 0x66, 0x77, 0x88, 0x99, 0xAB, 0xCD, 0xEF};
    uint8_t rx_buf[sizeof(tx_data)]{};
    data::MemorySource tx_src{tx_data, sizeof(tx_data)};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    spi::Bus_remote bus{session, 0};

    spi::MasterAccessConfig cfg{};
    spi::TransferDesc desc;
    spi::MasterAccessor accessor{bus, cfg};
    auto begun = accessor.beginAccess(::m5::hal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
    auto r     = accessor.transfer(desc, &tx_src, sizeof(tx_data), &rx_sink, sizeof(rx_buf));
    auto ended = accessor.endAccess();
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_TRUE(r.has_value()) << "transfer failed: " << error::toString(r.error());
    ASSERT_TRUE(m5hal_test_support::resultCompleted(ended)) << "end failed: " << error::toString(m5hal_test_support::resultOperation(ended));
    EXPECT_TRUE(tx_src.eof());
    ASSERT_EQ(rx_sink.written(), sizeof(rx_buf));
    for (size_t i = 0; i < sizeof(tx_data); ++i) {
        EXPECT_EQ(rx_buf[i], static_cast<uint8_t>(0xA0u + (i & 0x0Fu))) << "i=" << i;
    }
    EXPECT_EQ(server.spi_bus.transfer_calls, 1u);
}

// A peer that answers every Request with a Response carrying no terminal
// Report (or an empty payload) — exercises RemoteSession::checkResponse's
// protocol contract that a report-less response is a protocol violation.
struct NoReportResponsePeer {
    data::MuxFrameEncoder* enc = nullptr;
    bool empty_response        = false;

    void handle(const frame::View& view)
    {
        if (view.kind != frame::Kind::Request) {
            return;
        }
        if (empty_response) {
            (void)enc->writeFrame(frame::Kind::Response, view.b3, {});
            return;
        }
        uint8_t resp_buf[frame::kMaxPayload];
        data::MemorySink resp_sink{resp_buf, sizeof(resp_buf)};
        bytecode::BytecodeEncoder resp{resp_sink};
        // Terminator only: a well-formed script that reports nothing.
        auto r = resp.end();
        if (r.has_value()) {
            (void)enc->writeFrame(frame::Kind::Response, view.b3, {resp_buf, resp_sink.written()});
        }
    }

    static void onFrame(void* ctx, const frame::View& view)
    {
        static_cast<NoReportResponsePeer*>(ctx)->handle(view);
    }
};

static void runNoReportCase(bool empty_response)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    NoReportResponsePeer peer;
    peer.enc            = &pair.enc_b;
    peer.empty_response = empty_response;
    pair.dec_b.setFrameHandler(&NoReportResponsePeer::onFrame, &peer);
    session.setPeerPoll([](void* ctx) { static_cast<SessionPair*>(ctx)->pump(); }, &pair);

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e = enc.end();
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());
    auto req = session.request({script_buf, script.written()});
    ASSERT_TRUE(req.has_value()) << "err=" << error::toString(req.error());

    auto chk = session.checkResponse();
    ASSERT_FALSE(chk.has_value()) << "expected PROTOCOL_ERROR for a report-less response";
    EXPECT_EQ(chk.error(), error::error_t::PROTOCOL_ERROR);
}

TEST(RemoteSessionCheckResponse, MissingReportIsProtocolError)
{
    runNoReportCase(/*empty_response=*/false);
}

TEST(RemoteSessionCheckResponse, EmptyResponseIsProtocolError)
{
    runNoReportCase(/*empty_response=*/true);
}

// The remote I2C proxy encodes the transfer prefix into a fixed
// meta_buf[1 + PREFIX_CAPACITY]; a prefix_len beyond capacity must be rejected
// up front instead of overflowing the stack buffer in encodeI2cMeta.
TEST(RemoteI2cProxy, TransferRejectsOverlongPrefix)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote host_bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;
    desc.prefix_len = static_cast<uint8_t>(i2c::TransferDesc::PREFIX_CAPACITY + 1);

    auto r = transferI2cThroughAccessor(host_bus, cfg, desc, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(r.has_value()) << "expected INVALID_ARGUMENT for an over-length I2C prefix";
    EXPECT_EQ(r.error(), error::error_t::INVALID_ARGUMENT);
}

// HelloResp must serialize the server's statically registered bus capabilities
// as [proto_ver][flags][n]([bus_kind][bus_id])*n, and the host decoder must see
// them (spec/design/remote.md §hello).
static result_t<remote::Capabilities> decodeFrozenV1Hello(data::ConstDataSpan body)
{
    remote::Capabilities caps;
    if (body.size == 0) {
        caps.proto_ver           = 1;
        caps.supports_bus_create = true;
        return caps;
    }
    if (body.size < 3) {
        return m5::stl::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    caps.proto_ver = body.data[0];
    if (caps.proto_ver != 1) {
        return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    }
    caps.has_gpio            = (body.data[1] & 0x01u) != 0;
    caps.supports_bus_create = (body.data[1] & 0x02u) != 0;
    const size_t count       = body.data[2];
    const size_t prefix_size = 3 + count * 2;
    if (count > remote::Capabilities::kMaxEntries || body.size < prefix_size) {
        return m5::stl::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    caps.bus_count = count;
    for (size_t i = 0; i < count; ++i) {
        caps.buses[i].kind   = static_cast<types::bus_kind_t>(body.data[3 + i * 2]);
        caps.buses[i].bus_id = body.data[4 + i * 2];
    }
    if (caps.has_gpio && body.size >= prefix_size + 3) {
        caps.gpio_port_count = body.data[prefix_size];
        caps.gpio_pin_count  = static_cast<uint16_t>(static_cast<uint16_t>(body.data[prefix_size + 1]) |
                                                     (static_cast<uint16_t>(body.data[prefix_size + 2]) << 8));
    }
    // The frozen decoder intentionally ignores every byte after its v1 prefix.
    return caps;
}

TEST(RemoteHelloCompatibility, FrozenV1DecoderPreservesEmptyAndVersionMismatchBehavior)
{
    auto empty = decodeFrozenV1Hello({});
    ASSERT_TRUE(empty.has_value()) << "err=" << error::toString(empty.error());
    EXPECT_EQ(empty->proto_ver, 1);
    EXPECT_TRUE(empty->supports_bus_create);
    EXPECT_EQ(empty->bus_count, 0u);

    const uint8_t future_body[] = {static_cast<uint8_t>(remote::kProtocolVersion + 1), 0, 0};
    auto future                 = decodeFrozenV1Hello({future_body, sizeof(future_body)});
    ASSERT_FALSE(future.has_value());
    EXPECT_EQ(future.error(), error::error_t::UNSUPPORTED);
}

TEST(RemoteHelloCompatibility, FrozenV1DecoderSilentlyDefaultsATruncatedOptionalGpioTail)
{
    const uint8_t frozen_body[] = {1, 0x03, 0};
    auto decoded                = decodeFrozenV1Hello({frozen_body, sizeof(frozen_body)});
    ASSERT_TRUE(decoded.has_value()) << "err=" << error::toString(decoded.error());
    EXPECT_TRUE(decoded->has_gpio);
    EXPECT_TRUE(decoded->supports_bus_create);
    EXPECT_EQ(decoded->gpio_port_count, 0u);
    EXPECT_EQ(decoded->gpio_pin_count, 0u);
}

TEST(RemoteServerHandler, HelloRespReportsCapabilitiesAndRejectsFrozenV1Host)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server::Config server_config;
    server_config.max_transfer_rx = 64;
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}, server_config};

    PatternI2CBus i2c_bus{0x42, 16};
    i2c::MasterAccessConfig i2c_cfg{};
    i2c::MasterAccessor i2c_acc{i2c_bus, i2c_cfg};
    ASSERT_TRUE(server.registerI2C(0, i2c_acc).has_value());

    uart::AccessConfig uart_cfg{};
    EchoUARTBus uart_bus;
    uart::Accessor uart_acc{uart_bus, uart_cfg};
    ASSERT_TRUE(server.registerUART(2, uart_acc).has_value());

    handler.server = &server;

    auto hello = remote::RemoteServerHandler::handler(&handler, frame::Kind::HelloReq, 7, {}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    ASSERT_EQ(capture.frames[0].kind, frame::Kind::HelloResp);

    const auto& body = capture.frames[0].payload;
    // Frozen v1 hosts consume only this prefix and ignore the tail.
    ASSERT_GE(body.size(), 3u + 2u * 2u);
    EXPECT_EQ(body[0], remote::kProtocolVersion);
    EXPECT_EQ(body[2], 2u);
    EXPECT_EQ(body[3], static_cast<uint8_t>(types::bus_kind_t::I2C));
    EXPECT_EQ(body[4], 0u);
    EXPECT_EQ(body[5], static_cast<uint8_t>(types::bus_kind_t::UART));
    EXPECT_EQ(body[6], 2u);
    EXPECT_GT(body.size(), 7u);
    auto frozen = decodeFrozenV1Hello(data::ConstDataSpan{body.data(), body.size()});
    ASSERT_FALSE(frozen.has_value());
    EXPECT_EQ(frozen.error(), error::error_t::UNSUPPORTED);

    auto caps = remote::detail::decodeHelloCaps(data::ConstDataSpan{body.data(), body.size()});
    ASSERT_TRUE(caps.has_value()) << "err=" << error::toString(caps.error());
    EXPECT_EQ(caps->proto_ver, remote::kProtocolVersion);
    ASSERT_EQ(caps->bus_count, 2u);

    bool saw_i2c = false, saw_uart = false;
    for (size_t i = 0; i < caps->bus_count; ++i) {
        if (caps->buses[i].kind == types::bus_kind_t::I2C && caps->buses[i].bus_id == 0) {
            saw_i2c = true;
            EXPECT_TRUE(caps->buses[i].capabilities.supports(bus::BusFeature::MasterTransfer));
            EXPECT_TRUE(caps->buses[i].capabilities.supports(bus::BusFeature::Transmit));
            auto frequency = caps->buses[i].capabilities.limit(bus::BusLimit::MaxFrequencyHz);
            ASSERT_TRUE(frequency.has_value());
            EXPECT_EQ(frequency.value(), 400000u);
            auto rx = caps->buses[i].capabilities.limit(bus::BusLimit::MaxAtomicRxBytes);
            ASSERT_TRUE(rx.has_value());
            EXPECT_EQ(rx.value(), 64u);
        }
        if (caps->buses[i].kind == types::bus_kind_t::UART && caps->buses[i].bus_id == 2) {
            saw_uart = true;
            EXPECT_TRUE(caps->buses[i].capabilities.supports(bus::BusFeature::FullDuplex));
        }
    }
    EXPECT_TRUE(saw_i2c) << "I2C(0) capability missing from HelloResp";
    EXPECT_TRUE(saw_uart) << "UART(2) capability missing from HelloResp";
    EXPECT_FALSE(caps->has_gpio);
    EXPECT_TRUE(caps->has_bus_capabilities);
}

TEST(RemoteServerCapabilities, DirectionalI2SRegistrationMasksPhysicalBusSurface)
{
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    RecordingI2SBus physical_bus{64};
    i2s::AccessConfig cfg{};
    i2s::TxAccessor tx{physical_bus, cfg};
    i2s::RxAccessor rx{physical_bus, cfg};

    ASSERT_TRUE(server.registerI2S(0, tx).has_value());
    ASSERT_TRUE(server.registerI2S(1, rx).has_value());
    ASSERT_EQ(server.capabilityCount(), 2u);

    const auto tx_caps = server.capabilityAt(0).capabilities;
    EXPECT_TRUE(tx_caps.supports(bus::BusFeature::Transmit));
    EXPECT_FALSE(tx_caps.supports(bus::BusFeature::Receive));
    EXPECT_FALSE(tx_caps.supports(bus::BusFeature::FullDuplex));
    EXPECT_TRUE(tx_caps.limit(bus::BusLimit::MaxAtomicTxBytes).has_value());
    EXPECT_FALSE(tx_caps.limit(bus::BusLimit::MaxAtomicRxBytes).has_value());

    const auto rx_caps = server.capabilityAt(1).capabilities;
    EXPECT_FALSE(rx_caps.supports(bus::BusFeature::Transmit));
    EXPECT_TRUE(rx_caps.supports(bus::BusFeature::Receive));
    EXPECT_FALSE(rx_caps.supports(bus::BusFeature::FullDuplex));
    EXPECT_FALSE(rx_caps.limit(bus::BusLimit::MaxAtomicTxBytes).has_value());
    ASSERT_TRUE(rx_caps.limit(bus::BusLimit::MaxAtomicRxBytes).has_value());
    EXPECT_EQ(rx_caps.limit(bus::BusLimit::MaxAtomicRxBytes).value(), remote::kMaxTransferRx);
}

TEST(RemoteHelloCompatibility, NewDecoderRequiresVersionFlagAndIntervalTlv)
{
    const uint8_t current[] = {2, 8, 0, 6, 2, 4, 0xe8, 3, 0, 0};
    std::array<uint8_t, sizeof(current)> body{};
    std::copy(std::begin(current), std::end(current), body.begin());
    auto good = remote::detail::decodeHelloCaps({body.data(), body.size()});
    ASSERT_TRUE(good.has_value()) << error::toString(good.error());
    EXPECT_TRUE(good->supports_wait_outcome);
    EXPECT_EQ(good->server_max_interval_ms, 1000u);
    body[0]  = 1;
    auto old = remote::detail::decodeHelloCaps({body.data(), body.size()});
    ASSERT_FALSE(old.has_value());
    EXPECT_EQ(old.error(), error::error_t::UNSUPPORTED);
    body[0]      = 2;
    body[1]      = 0;
    auto no_flag = remote::detail::decodeHelloCaps({body.data(), body.size()});
    ASSERT_FALSE(no_flag.has_value());
    EXPECT_EQ(no_flag.error(), error::error_t::UNSUPPORTED);
    const uint8_t no_tlv[] = {2, 8, 0, 0};
    auto missing           = remote::detail::decodeHelloCaps({no_tlv, sizeof(no_tlv)});
    ASSERT_FALSE(missing.has_value());
    EXPECT_EQ(missing.error(), error::error_t::PROTOCOL_ERROR);
    auto empty = remote::detail::decodeHelloCaps({});
    ASSERT_FALSE(empty.has_value());
    EXPECT_EQ(empty.error(), error::error_t::UNSUPPORTED);
}

TEST(RemoteHelloCompatibility, UnknownExtensionTagIsSkippedAndAdvertisedTruncationIsRejected)
{
    const uint8_t unknown[] = {remote::kProtocolVersion, 0x08, 0, 9, 2, 4, 0xe8, 3, 0, 0, 0x7F, 1, 0xA5};
    auto skipped            = remote::detail::decodeHelloCaps({unknown, sizeof(unknown)});
    ASSERT_TRUE(skipped.has_value()) << "err=" << error::toString(skipped.error());
    EXPECT_TRUE(skipped->supports_wait_outcome);

    const uint8_t truncated[] = {remote::kProtocolVersion, 0x08, 0, 10, 2, 4, 0xe8, 3, 0, 0, 0x7F, 1, 0xA5};
    auto rejected             = remote::detail::decodeHelloCaps({truncated, sizeof(truncated)});
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::PROTOCOL_ERROR);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}

TEST(RemoteAtomicTransfer, SpiEndUsesTheSamePublicProjectionAsThePeer)
{
    class EndingSPIBus : public SplitRxSPIBus {
    public:
        EndingSPIBus() : SplitRxSPIBus{64}
        {
        }
        bus::EndState ending     = bus::EndState::Unknown;
        error::error_t operation = error::error_t::OK, ending_error = error::error_t::OK;
        result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
        {
            context.runtime.ending       = ending;
            context.runtime.ending_error = ending_error;
            if (operation != error::error_t::OK) return m5::stl::make_unexpected(operation);
            return {};
        }
    };
    using E = error::error_t;
    struct Case {
        bus::EndState ending;
        E operation;
        E ending_error;
        E expected;
    };
    const Case cases[] = {
        {bus::EndState::Unknown, E::OK, E::OK, E::OK},
        {bus::EndState::Released, E::OK, E::OK, E::OK},
        {bus::EndState::Released, E::IO_ERROR, E::OK, E::IO_ERROR},
        {bus::EndState::Stuck, E::OK, E::OK, E::UNKNOWN_ERROR},
        {bus::EndState::Unknown, E::ASYNC_RUNNING, E::OK, E::UNKNOWN_ERROR},
        {bus::EndState::Stuck, E::TIMEOUT_ERROR, E::IO_ERROR, E::TIMEOUT_ERROR},
    };
    for (const auto& item : cases) {
        SCOPED_TRACE(::testing::Message()
                     << "operation=" << static_cast<int>(item.operation) << " ending=" << static_cast<int>(item.ending)
                     << " ending_error=" << static_cast<int>(item.ending_error));
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
        remote::RemoteServerHandler handler;
        uint8_t scratch[remote::kMaxScriptSize];
        remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
        EndingSPIBus device_bus;
        device_bus.ending       = item.ending;
        device_bus.operation    = item.operation;
        device_bus.ending_error = item.ending_error;
        spi::MasterAccessor device_acc{device_bus, spi::MasterAccessConfig{}};
        auto registered = server.registerSPI(0, device_acc);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        attachRealServer(session, adapter, handler, server);
        spi::Bus_remote host_bus{session, 0};
        spi::MasterAccessor host{host_bus, spi::MasterAccessConfig{}};
        auto begun = host.beginAccess();
        ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
        const auto observed = bus::detail::AccessEnd::finish(host);
        EXPECT_EQ(observed.ending(), item.ending);
        auto ended = bus::detail::accessEndResult(observed);
        EXPECT_EQ(ended.has_value(), item.expected == E::OK);
        if (!ended.has_value()) EXPECT_EQ(ended.error(), item.expected);
        EXPECT_FALSE(host.inAccess());
    }
}
