// SPDX-License-Identifier: MIT
#ifndef M5_HAL_REMOTE_SERVER_INL_
#define M5_HAL_REMOTE_SERVER_INL_

#include "./server.hpp"

#include "../diag.hpp"

#include <string.h>

namespace m5::hal::v2::remote {

using remote_error_t = m5::hal::v2::error::error_t;

namespace detail {

using bus::wire::getU32;
using bus::wire::putU32;

bool targetsBus(uint8_t opcode)
{
    using bytecode::OpCode;
    switch (static_cast<OpCode>(opcode)) {
        case OpCode::BusCreate:
        case OpCode::BusConfigure:
        case OpCode::BusWait:
        case OpCode::BusBeginTransaction:
        case OpCode::BusEndTransaction:
        case OpCode::BusTransfer:
        case OpCode::BusStreamTransfer:
            return true;
        default:
            return false;
    }
}

}  // namespace detail

// ---- Server -----------------------------------------------------------------

void Server::checkScratch()
{
    M5HAL_ASSERT(_scratch.data != nullptr && _scratch.size >= kMaxScriptSize,
                 "Server: response_scratch must hold at least kMaxScriptSize (%u) bytes",
                 static_cast<unsigned>(kMaxScriptSize));
    if (_scratch.data == nullptr || _scratch.size < kMaxScriptSize) {
        _scratch = data::DataSpan{};
    }
}

void Server::initRunnerHooks()
{
    _runner.setIntervalCap(accessWaitLimit());
    _runner.setStreamTransferHandler(&streamTransferThunk, this);
    _runner.setCapabilityRxCeiling(_config.max_transfer_rx < kMaxTransferRx ? _config.max_transfer_rx
                                                                            : static_cast<uint32_t>(kMaxTransferRx));
}

void Server::beginFrameRequest(uint8_t seq, data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec)
{
    _current_seq            = seq;
    _current_enc            = &enc;
    _current_dec            = &dec;
    _in_frame_request       = true;
    _defer_current_response = false;
}

void Server::endFrameRequest()
{
    _current_enc      = nullptr;
    _current_dec      = nullptr;
    _in_frame_request = false;
}

result_t<void> Server::recordCapability(types::bus_kind_t kind, uint8_t bus_id)
{
    // Idempotent: re-registering the same (kind, bus_id) pair is a no-op success
    // so that Server::register* can be called multiple times without exhausting
    // kMaxEntries (e.g. on reconnect).
    for (size_t i = 0; i < _cap_count; ++i) {
        if (_caps[i].kind == kind && _caps[i].bus_id == bus_id) {
            auto capabilities = _runner.busCapabilities(kind, bus_id);
            if (!capabilities.has_value()) {
                return m5::stl::make_unexpected(capabilities.error());
            }
            _caps[i].capabilities = capabilities.value();
            return {};
        }
    }
    if (_cap_count >= Capabilities::kMaxEntries) {
        return m5::stl::make_unexpected(remote_error_t::OUT_OF_RESOURCE);
    }
    auto capabilities = _runner.busCapabilities(kind, bus_id);
    if (!capabilities.has_value()) {
        return m5::stl::make_unexpected(capabilities.error());
    }
    _caps[_cap_count].kind         = kind;
    _caps[_cap_count].bus_id       = bus_id;
    _caps[_cap_count].capabilities = capabilities.value();
    ++_cap_count;
    return {};
}

void Server::removeCapability(types::bus_kind_t kind, uint8_t bus_id)
{
    for (size_t i = 0; i < _cap_count; ++i) {
        if (_caps[i].kind == kind && _caps[i].bus_id == bus_id) {
            _caps[i] = _caps[--_cap_count];
            break;
        }
    }
}

void Server::setBusCreateHandler(bus_create_app_fn_t fn, void* ctx)
{
    _bus_create_app_fn  = fn;
    _bus_create_app_ctx = ctx;
    _runner.setBusCreateHandler(&busCreateThunk, this);
    _runner.setGpioAllowlistHandler(&gpioAllowlistThunk, this);
}

result_t<void> Server::busCreateThunk(void* ctx, bool create, types::bus_kind_t kind, uint8_t bus_id,
                                      data::ConstDataSpan pin_config)
{
    return static_cast<Server*>(ctx)->handleBusCreate(create, kind, bus_id, pin_config);
}

result_t<void> Server::handleBusCreate(bool create, types::bus_kind_t kind, uint8_t bus_id,
                                       data::ConstDataSpan pin_config)
{
    if (_bus_create_app_fn == nullptr) {
        return m5::stl::make_unexpected(remote_error_t::UNSUPPORTED);
    }
    if (!create && _pending_stream.active && kind == _pending_stream.kind && bus_id == _pending_stream.bus_id) {
        abortPendingStream();
    }
    auto r = _bus_create_app_fn(_bus_create_app_ctx, create, kind, bus_id, pin_config);
    if (!r.has_value()) {
        return r;
    }
    if (create) {
        auto recorded = recordCapability(kind, bus_id);
        if (!recorded.has_value()) {
            // The application-side create already committed. Compensate it
            // before reporting the capability-registration failure so a
            // failed request cannot retain a hidden binding or pool slot.
            auto released = _bus_create_app_fn(_bus_create_app_ctx, false, kind, bus_id, data::ConstDataSpan{});
            if (!released.has_value()) {
                return released;
            }
            return recorded;
        }
        return {};
    }
    removeCapability(kind, bus_id);
    return {};
}

result_t<void> Server::gpioAllowlistThunk(void* ctx, const uint8_t* pins, size_t count)
{
    return static_cast<Server*>(ctx)->handleGpioAllowlist(pins, count);
}

// The generic runner exposes this optional opcode, but the standard Server
// cannot own an application-specific physical GPIO provider. Applications
// must configure GPIOGroup directly; the standard handler rejects allowlist
// construction until an ownership-safe provider API exists.
result_t<void> Server::handleGpioAllowlist(const uint8_t* pins, size_t count)
{
    (void)pins;
    (void)count;
    return m5::stl::make_unexpected(remote_error_t::UNSUPPORTED);
}

result_t<void> Server::streamTransferThunk(void* ctx, const bytecode::BytecodeRunner::StreamTransferDesc& desc)
{
    return static_cast<Server*>(ctx)->handleStreamTransfer(desc);
}

result_t<void> Server::handleStreamTransfer(const bytecode::BytecodeRunner::StreamTransferDesc& desc)
{
    if (!_runner.hasBinding(desc.kind, desc.bus_id)) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    if (!_in_frame_request || _current_enc == nullptr || _current_dec == nullptr) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    auto interval = _runner.pendingInterval(desc.kind, desc.bus_id);
    if (!interval.has_value()) return m5::stl::make_unexpected(interval.error());
    if (!interval->forever() && interval->microseconds() == 0)
        return m5::stl::make_unexpected(remote_error_t::TIMEOUT_ERROR);
    if (desc.meta.size > sizeof(_pending_stream.meta)) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }

    if (desc.tx_len == 0 && desc.rx_len == 0) {
        size_t actual_tx = 0;
        size_t actual_rx = 0;
        return _runner.streamTransferChunk(desc.kind, desc.bus_id, desc.meta, data::ConstDataSpan{}, data::DataSpan{},
                                           actual_tx, actual_rx);
    }

    if (_pending_stream.active) {
        return m5::stl::make_unexpected(remote_error_t::BUSY);
    }
    const bool spi_tx = desc.kind == types::bus_kind_t::SPI;
    if (spi_tx && (desc.tx_len == 0 || desc.rx_len != 0)) {
        return m5::stl::make_unexpected(remote_error_t::UNSUPPORTED);
    }
    if (spi_tx && _current_dec->source(desc.stream_id) != nullptr) {
        return m5::stl::make_unexpected(remote_error_t::BUSY);
    }
    data::Source* rx_src = nullptr;
    if (desc.tx_len > 0) {
        rx_src = _current_dec->createBlockStream(desc.stream_id);
        if (rx_src == nullptr) {
            return m5::stl::make_unexpected(remote_error_t::OUT_OF_RESOURCE);
        }
    }

    auto& stream     = _pending_stream;
    stream           = PendingStreamTransfer{};
    stream.active    = true;
    stream.seq       = _current_seq;
    stream.kind      = desc.kind;
    stream.bus_id    = desc.bus_id;
    stream.stream_id = desc.stream_id;
    stream.tx_len    = desc.tx_len;
    stream.rx_len    = desc.rx_len;
    stream.rx_src    = rx_src;
    stream.dec       = desc.tx_len > 0 ? _current_dec : nullptr;
    if (spi_tx) {
        // This ID was unused, so createBlockStream made a BlockSource.
        // Its temporary EOF must not finish the SPI transfer mid-request.
        stream.spi_source.emplace(*static_cast<data::BlockSource*>(rx_src), desc.tx_len);
        auto started =
            _runner.startSpiStream(desc.bus_id, desc.meta, *stream.spi_source, desc.tx_len, stream.owns_spi_access);
        if (!started.has_value()) {
            abortPendingStream();
            return m5::stl::make_unexpected(started.error());
        }
        stream.spi_accessor = *started;
    } else if (desc.meta.size != 0) {
        stream.meta_size = desc.meta.size;
        ::memcpy(stream.meta, desc.meta.data, desc.meta.size);
    }
    _defer_current_response = true;
    return {};
}

result_t<void> Server::writeDeferredResponse(data::MuxFrameEncoder& enc, const PendingStreamTransfer& stream)
{
    if ((stream.seq & 0x80) != 0) {
        return {};
    }
    uint8_t resp_buf[frame::kMaxPayload];
    data::MemorySink resp_sink{resp_buf, sizeof(resp_buf)};
    bytecode::BytecodeEncoder resp{resp_sink};
    uint8_t totals[8];
    detail::putU32(totals, static_cast<uint32_t>(stream.tx_consumed));
    detail::putU32(totals + 4, static_cast<uint32_t>(stream.rx_produced));
    auto r = resp.storeData(kDefaultStoreId, {totals, sizeof(totals)});
    if (r.has_value()) {
        r = error::isError(stream.status) ? resp.reportError(stream.status, 0) : resp.reportComplete(stream.status);
    }
    if (r.has_value()) {
        r = resp.reportOutcome(stream.outcome);
    }
    if (r.has_value()) {
        r = resp.end();
    }
    if (!r.has_value()) {
        return m5::stl::make_unexpected(r.error());
    }
    if (auto queued = enc.writeFrame(frame::Kind::Response, stream.seq, {resp_buf, resp_sink.written()});
        !queued.has_value()) {
        return m5::stl::make_unexpected(queued.error());
    }
    return {};
}

void Server::cancelPendingSpiInput()
{
    auto& stream = _pending_stream;
    stream.spi_source->close(false);
    stream.dec->discardBlockStream(stream.stream_id);
}

void Server::finishPendingSpi(remote_error_t status, remote_error_t drain_error)
{
    auto& stream = _pending_stream;
    if (error::isError(status) || error::isError(drain_error)) {
        cancelPendingSpiInput();
    } else {
        stream.spi_source->close();
    }
    auto transfer       = stream.spi_accessor->getLastTransferStatus();
    const bool complete = transfer.has_value() && transfer->completion == bus::CompletionLevel::Complete;
    auto ended          = bus::EndResult::notRun();
    // Join with the Source and mux queue still alive. endAccess releases CS
    // after the backend has reclaimed its queued DMA descriptors. Successful
    // streams can leave a peer-owned Access open for its next operation.
    if (stream.owns_spi_access || error::isError(status) || error::isError(drain_error) || !complete ||
        transfer->totals.tx != stream.tx_len) {
        ended    = _runner.finishSpiStream(stream.bus_id, *stream.spi_accessor, drain_error);
        transfer = stream.spi_accessor->getLastTransferStatus();
    }
    stream.tx_consumed = 0;
    if (transfer.has_value() && transfer->completion == bus::CompletionLevel::Complete) {
        stream.tx_consumed = transfer->totals.tx;
    }
    if (!error::isError(status)) {
        if (transfer.has_value() && error::isError(transfer->error)) {
            status = transfer->error;
        } else if (error::isError(ended.operation())) {
            status = ended.operation();
        } else if (stream.tx_consumed != stream.tx_len) {
            status = remote_error_t::BUFFER_UNDERFLOW;
        }
    }
    stream.status = status;
    stream.outcome =
        bus::TransferResult<void>::failure(status, ended.ending(), bus::TransferStage::Data, ended.endingError());
    stream.spi_accessor = nullptr;
    stream.spi_source.reset();
}

result_t<void> Server::completePendingStream(data::MuxFrameEncoder& enc, remote_error_t status,
                                             remote_error_t drain_error)
{
    auto& stream = _pending_stream;
    if (!stream.active) return {};
    if (stream.spi_accessor != nullptr) {
        finishPendingSpi(status, drain_error);
    } else {
        stream.status  = status;
        stream.outcome = _runner.executionOutcome(status);
    }
    if (stream.dec != nullptr) {
        stream.dec->destroyStream(stream.stream_id);
        stream.dec    = nullptr;
        stream.rx_src = nullptr;
    }
    // A UART TX timeout after a confirmed prefix may finish as short success.
    if (status == remote_error_t::OK && stream.tx_consumed != 0 &&
        stream.outcome.operation() == remote_error_t::TIMEOUT_ERROR) {
        stream.outcome = bus::TransferResult<void>::failure(remote_error_t::OK, stream.outcome.ending(),
                                                            stream.outcome.stage(), stream.outcome.endingError());
    }
    stream.response_pending = true;
    return flushPendingStreamResponse(enc);
}

result_t<void> Server::flushPendingStreamResponse(data::MuxFrameEncoder& enc)
{
    if ((_pending_stream.seq & 0x80) == 0 && enc.output().blockCount() >= data::BlockSource::kMaxBlocks) return {};
    auto sent = writeDeferredResponse(enc, _pending_stream);
    if (sent.has_value()) abortPendingStream();
    return sent;
}

void Server::abortPendingStream()
{
    if (!_pending_stream.active) {
        return;
    }
    if (_pending_stream.spi_accessor != nullptr) {
        finishPendingSpi(remote_error_t::CLOSED);
    }
    if (_pending_stream.dec != nullptr) {
        _pending_stream.dec->destroyStream(_pending_stream.stream_id);
    }
    _pending_stream         = PendingStreamTransfer{};
    _defer_current_response = false;
}

Server::~Server()
{
    abortPendingStream();
}

result_t<void> Server::poll(data::MuxFrameEncoder& enc, uint32_t now_ms)
{
    if (!_pending_stream.active) {
        return {};
    }
    if (_pending_stream.response_pending) return flushPendingStreamResponse(enc);
    if (!_pending_stream.has_progress_time) {
        _pending_stream.last_progress_ms  = now_ms;
        _pending_stream.has_progress_time = true;
    }
    auto waitForProgress = [&]() -> result_t<void> {
        const uint32_t idle_ms = now_ms - _pending_stream.last_progress_ms;
        if (idle_ms <= _pending_stream_timeout_ms) return {};
        M5HAL_DIAG("stream timeout bus_id=%u stream_id=%u elapsed_ms=%u limit_ms=%u",
                   static_cast<unsigned>(_pending_stream.bus_id), static_cast<unsigned>(_pending_stream.stream_id),
                   static_cast<unsigned>(idle_ms), static_cast<unsigned>(_pending_stream_timeout_ms));
        if (_pending_stream.spi_accessor != nullptr) {
            cancelPendingSpiInput();
            _pending_stream.spi_draining = true;
            _pending_stream.status       = remote_error_t::TIMEOUT_ERROR;
            return {};
        }
        return completePendingStream(enc, remote_error_t::TIMEOUT_ERROR);
    };
    if (_pending_stream.spi_accessor != nullptr) {
        auto drained = spi::detail::DeferredTx::poll(*_pending_stream.spi_accessor);
        if (!drained.has_value()) {
            return completePendingStream(enc, _pending_stream.status, drained.error());
        }
        if (*drained) {
            return completePendingStream(enc, _pending_stream.status);
        }
        if (_pending_stream.spi_draining) {
            return {};
        }
        const auto consumed = _pending_stream.spi_source->consumed();
        if (consumed != _pending_stream.tx_consumed) {
            _pending_stream.tx_consumed      = consumed;
            _pending_stream.last_progress_ms = now_ms;
        }
        return waitForProgress();
    }
    auto interval = _runner.pendingInterval(_pending_stream.kind, _pending_stream.bus_id);
    if (!interval.has_value()) return completePendingStream(enc, interval.error());
    if (_pending_stream.tx_consumed == 0 && _pending_stream.rx_produced == 0 && !interval->forever() &&
        interval->microseconds() == 0)
        return completePendingStream(enc, remote_error_t::TIMEOUT_ERROR);
    while (_pending_stream.tx_consumed < _pending_stream.tx_len ||
           _pending_stream.rx_produced < _pending_stream.rx_len) {
        data::ConstDataSpan tx_chunk{};
        const bool need_tx = _pending_stream.tx_consumed < _pending_stream.tx_len;
        if (need_tx) {
            if (_pending_stream.rx_src == nullptr) {
                return completePendingStream(enc, remote_error_t::INVALID_STATE);
            }
            const size_t remaining_tx = static_cast<size_t>(_pending_stream.tx_len) - _pending_stream.tx_consumed;
            const size_t max_tx       = remaining_tx < frame::kMaxDataPayload ? remaining_tx : frame::kMaxDataPayload;
            auto p                    = _pending_stream.rx_src->peek(max_tx);
            if (!p.has_value()) {
                return completePendingStream(enc, p.error());
            }
            if (p.value().size == 0) {
                return waitForProgress();
            }
            tx_chunk = p.value();
        }

        uint8_t rx_buf[frame::kMaxDataPayload];
        const size_t remaining_rx = _pending_stream.rx_len > _pending_stream.rx_produced
                                        ? static_cast<size_t>(_pending_stream.rx_len) - _pending_stream.rx_produced
                                        : 0;
        // UART transfer() is ordered write-then-read. Keeping RX empty
        // until all TX bytes have been accepted preserves that contract
        // even though the stream protocol chunks large requests.
        const size_t want_rx = (_pending_stream.kind == types::bus_kind_t::UART && need_tx)
                                   ? 0
                                   : (remaining_rx < sizeof(rx_buf) ? remaining_rx : sizeof(rx_buf));
        if (want_rx != 0 && enc.output().blockCount() + 1 >= data::BlockSource::kMaxBlocks) {
            return waitForProgress();
        }
        size_t actual_tx   = 0;
        size_t actual_rx   = 0;
        const bool started = _pending_stream.tx_consumed != 0 || _pending_stream.rx_produced != 0;
        // After admission, chunk-to-chunk waiting shares the stream's
        // existing progress timeout rather than revisiting the start wait.
        const uint32_t idle_ms = now_ms - _pending_stream.last_progress_ms;
        const bus::Wait continuation_wait{
            bus::WaitFor::ms(idle_ms < _pending_stream_timeout_ms ? _pending_stream_timeout_ms - idle_ms : 1)};
        const bus::Wait* chunk_wait = started ? &continuation_wait : nullptr;
        result_t<void> r;
        if (_pending_stream.kind == types::bus_kind_t::UART && !need_tx && _pending_stream.rx_produced != 0) {
            r = _runner.uartReadContinuationChunk(_pending_stream.bus_id, data::DataSpan{rx_buf, want_rx}, actual_rx,
                                                  chunk_wait);
        } else {
            r = _runner.streamTransferChunk(_pending_stream.kind, _pending_stream.bus_id, pendingMeta(), tx_chunk,
                                            data::DataSpan{rx_buf, want_rx}, actual_tx, actual_rx, chunk_wait);
        }
        if (!r.has_value() && r.error() == remote_error_t::TIMEOUT_ERROR &&
            _pending_stream.kind == types::bus_kind_t::UART && need_tx && _pending_stream.tx_consumed != 0) {
            return completePendingStream(enc, remote_error_t::OK);
        }
        if (!r.has_value() && error::isError(_runner.executionOutcome(r.error()).operation())) {
            return completePendingStream(enc, r.error());
        }
        if (actual_tx > tx_chunk.size || actual_rx > want_rx) {
            return completePendingStream(enc, remote_error_t::IO_ERROR);
        }
        if (actual_rx != 0) {
            if (auto queued = enc.writeFrame(frame::Kind::Data, _pending_stream.stream_id, {rx_buf, actual_rx});
                !queued.has_value()) {
                return completePendingStream(enc, queued.error());
            }
            _pending_stream.rx_produced += actual_rx;
            _pending_stream.last_progress_ms = now_ms;
        }
        if (need_tx && actual_tx != 0) {
            auto adv = _pending_stream.rx_src->advance(actual_tx);
            if (!adv.has_value()) {
                return completePendingStream(enc, adv.error());
            }
            _pending_stream.tx_consumed += actual_tx;
            _pending_stream.last_progress_ms = now_ms;
        }

        if (!r.has_value()) return completePendingStream(enc, r.error());
        const auto outcome = _runner.executionOutcome(remote_error_t::OK);
        const auto ended   = bus::detail::observedEnd(remote_error_t::OK, outcome.ending(), outcome.endingError());
        if (!bus::detail::accessEndResult(ended).has_value()) {
            // Preserve the accepted counts and return the peer's ending.
            // Starting another chunk could reuse a bus that failed to close.
            return completePendingStream(enc, remote_error_t::OK);
        }

        // A short receive, including zero on I/O timeout, completes RX.
        // Retain the actual count and let any remaining TX finish.
        if (want_rx != 0 && actual_rx < want_rx) {
            _pending_stream.rx_len = _pending_stream.rx_produced;
        }
        if (_pending_stream.tx_consumed == _pending_stream.tx_len &&
            _pending_stream.rx_produced == _pending_stream.rx_len) {
            break;
        }
        // UART TX stays ordered before RX, even across Data frames.
        if (_pending_stream.kind == types::bus_kind_t::UART) {
            if (_pending_stream.tx_consumed >= _pending_stream.tx_len &&
                _pending_stream.rx_produced < _pending_stream.rx_len) {
                return {};
            }
        }
        if (actual_tx == 0) {
            if (actual_rx == 0) {
                return waitForProgress();
            }
            if (need_tx) {
                return {};
            }
            continue;
        }
        if (need_tx) {
            if (_pending_stream.tx_consumed >= _pending_stream.tx_len &&
                _pending_stream.rx_produced < _pending_stream.rx_len) {
                return {};
            }
        }
    }

    if (_pending_stream.tx_consumed >= _pending_stream.tx_len &&
        _pending_stream.rx_produced >= _pending_stream.rx_len) {
        return completePendingStream(enc, _pending_stream.status);
    }
    return {};
}

result_t<void> Server::registerI2C(uint8_t bus_id, i2c::MasterAccessor& acc)
{
    if (!acc.getConfig().configured()) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    auto r = _runner.registerI2C(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    return recordCapability(types::bus_kind_t::I2C, bus_id);
}

result_t<void> Server::registerSPI(uint8_t bus_id, spi::MasterAccessor& acc)
{
    if (!acc.getConfig().configured()) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    auto r = _runner.registerSPI(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    return recordCapability(types::bus_kind_t::SPI, bus_id);
}

result_t<void> Server::registerUART(uint8_t bus_id, uart::Accessor& acc)
{
    if (!(acc.tx().getConfig().ioWaitsRepresentable() && acc.rx().getConfig().ioWaitsRepresentable()))
        return m5::stl::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!acc.tx().getConfig().configured()) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    if (!acc.rx().getConfig().configured()) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    const auto& cfg = acc.getConfig();
    if ((!bus::detail::waitFitsMilliseconds(acc.rx().getConfig().first_byte_timeout) ||
         bus::detail::waitMilliseconds(acc.rx().getConfig().first_byte_timeout) > _config.max_bus_timeout_ms) ||
        (!bus::detail::waitFitsMilliseconds(acc.rx().getConfig().inter_byte_timeout) ||
         bus::detail::waitMilliseconds(acc.rx().getConfig().inter_byte_timeout) > _config.max_bus_timeout_ms) ||
        (!bus::detail::waitFitsMilliseconds(acc.rx().getConfig().write_timeout) ||
         bus::detail::waitMilliseconds(acc.rx().getConfig().write_timeout) > _config.max_bus_timeout_ms) ||
        (!bus::detail::waitFitsMilliseconds(cfg.write_timeout) ||
         bus::detail::waitMilliseconds(cfg.write_timeout) > _config.max_bus_timeout_ms)) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerUART(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    return recordCapability(types::bus_kind_t::UART, bus_id);
}

result_t<void> Server::registerI2S(uint8_t bus_id, i2s::Accessor& acc)
{
    if (!(acc.tx().getConfig().ioWaitsRepresentable() && acc.rx().getConfig().ioWaitsRepresentable()))
        return m5::stl::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!acc.tx().getConfig().configured()) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    if (!acc.rx().getConfig().configured()) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    const auto& cfg = acc.getConfig();
    if ((!bus::detail::waitFitsMilliseconds(cfg.write_timeout) ||
         bus::detail::waitMilliseconds(cfg.write_timeout) > _config.max_bus_timeout_ms) ||
        (!bus::detail::waitFitsMilliseconds(acc.rx().getConfig().read_timeout) ||
         bus::detail::waitMilliseconds(acc.rx().getConfig().read_timeout) > _config.max_bus_timeout_ms)) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerI2S(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    return recordCapability(types::bus_kind_t::I2S, bus_id);
}

result_t<void> Server::registerI2S(uint8_t bus_id, i2s::TxAccessor& acc)
{
    if (!(acc.getConfig().ioWaitsRepresentable())) return m5::stl::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!acc.getConfig().configured()) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    const auto& cfg = acc.getConfig();
    if ((!bus::detail::waitFitsMilliseconds(cfg.write_timeout) ||
         bus::detail::waitMilliseconds(cfg.write_timeout) > _config.max_bus_timeout_ms)) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerI2S(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    return recordCapability(types::bus_kind_t::I2S, bus_id);
}

result_t<void> Server::registerI2S(uint8_t bus_id, i2s::RxAccessor& acc)
{
    if (!(acc.getConfig().ioWaitsRepresentable())) return m5::stl::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!acc.getConfig().configured()) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    const auto& cfg = acc.getConfig();
    if ((!bus::detail::waitFitsMilliseconds(cfg.read_timeout) ||
         bus::detail::waitMilliseconds(cfg.read_timeout) > _config.max_bus_timeout_ms)) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerI2S(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    return recordCapability(types::bus_kind_t::I2S, bus_id);
}

result_t<void> Server::registerPDM(uint8_t bus_id, pdm::RxAccessor& acc)
{
    if (!(acc.getConfig().ioWaitsRepresentable())) return m5::stl::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!acc.getConfig().configured()) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_STATE);
    }
    if ((!bus::detail::waitFitsMilliseconds(acc.getConfig().read_timeout) ||
         bus::detail::waitMilliseconds(acc.getConfig().read_timeout) > _config.max_bus_timeout_ms)) {
        return m5::stl::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerPDM(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    return recordCapability(types::bus_kind_t::PDM, bus_id);
}

remote_error_t Server::prescan(data::ConstDataSpan script, size_t& offset) const
{
    // One pass over the length-prefixed instructions. Only the execution-
    // policy checks live here (delay budget, bus timeouts); malformed
    // scripts fall through so the runner reports them with its own,
    // more precise error and offset.
    size_t at            = 0;
    uint64_t delay_total = 0;
    bool stream_must_end = false;
    while (at < script.size) {
        const auto lv = bytecode::decodeLenVar(data::ConstDataSpan{script.data + at, script.size - at});
        if (lv.consumed == 0 || !lv.valid || lv.value == 0) {
            break;  // terminator or malformed -> the runner decides
        }
        const size_t instr_at = at;
        at += lv.consumed;
        if (lv.value > script.size - at) {
            break;  // truncated -> the runner reports it
        }
        const uint8_t opcode = script.data[at];
        const data::ConstDataSpan payload{script.data + at + 1, lv.value - 1};
        at += lv.value;

        if (stream_must_end) {
            M5HAL_DIAG("script rejected offset=%zu reason=stream-not-terminal", instr_at);
            offset = instr_at;
            return remote_error_t::INVALID_ARGUMENT;
        }
        if (_pending_stream.active && payload.size >= 2 && detail::targetsBus(opcode) &&
            payload.data[0] == static_cast<uint8_t>(_pending_stream.kind) &&
            payload.data[1] == _pending_stream.bus_id) {
            offset = instr_at;
            return remote_error_t::BUSY;
        }

        if (opcode == static_cast<uint8_t>(bytecode::OpCode::DelayMs)) {
            if (payload.size >= 4) {
                delay_total += detail::getU32(payload.data);
                if (delay_total > _config.max_delay_ms) {
                    M5HAL_DIAG("script rejected offset=%zu reason=delay-budget delay_total=%llu limit_ms=%u", instr_at,
                               static_cast<unsigned long long>(delay_total),
                               static_cast<unsigned>(_config.max_delay_ms));
                    offset = instr_at;
                    return remote_error_t::INVALID_ARGUMENT;
                }
            }
        } else if (opcode == static_cast<uint8_t>(bytecode::OpCode::BusConfigure)) {
            if (payload.size >= 2) {
                const data::ConstDataSpan cfg{payload.data + 2, payload.size - 2};
                bool exceeded = false;
                switch (static_cast<types::bus_kind_t>(payload.data[0])) {
                    case types::bus_kind_t::I2C:
                        // Stall tolerance is independent of the server's
                        // interval ceiling. The selected backend validates H.
                        break;
                    case types::bus_kind_t::UART:
                        exceeded = bus::WireCodec<uart::AccessConfig>::timeoutsExceed(cfg, _config.max_bus_timeout_ms);
                        break;
                    case types::bus_kind_t::I2S:
                        exceeded = bus::WireCodec<i2s::AccessConfig>::timeoutsExceed(cfg, _config.max_bus_timeout_ms);
                        break;
                    case types::bus_kind_t::PDM:
                        exceeded = bus::WireCodec<pdm::AccessConfig>::timeoutsExceed(cfg, _config.max_bus_timeout_ms);
                        break;
                    // SPI carries no access interval in its wire configuration;
                    // the server operator supplies that budget.
                    default:
                        break;
                }
                if (exceeded) {
                    M5HAL_DIAG("script rejected offset=%zu reason=bus-timeout kind=%u", instr_at,
                               static_cast<unsigned>(payload.data[0]));
                    offset = instr_at;
                    return remote_error_t::INVALID_ARGUMENT;
                }
            }
        } else if (opcode == static_cast<uint8_t>(bytecode::OpCode::BusTransfer)) {
            // payload: [kind:1][bus_id:1][store_id:1][rx_len:LenVar]...
            // (mirrors BytecodeRunner::opBusTransfer). Cap the up-front rx
            // allocation a wire message can request. When the data is stored
            // for the response, also cap it to the response frame capacity
            // before any non-idempotent bus read can run.
            if (payload.size > 3) {
                const bool stores_rx = payload.data[2] != bytecode::kDiscardStoreId;
                const auto rx_len    = bytecode::decodeLenVar(data::ConstDataSpan{payload.data + 3, payload.size - 3});
                const auto limit =
                    (stores_rx && _config.max_transfer_rx > kMaxTransferRx) ? kMaxTransferRx : _config.max_transfer_rx;
                if (rx_len.valid && rx_len.consumed != 0 && rx_len.value > limit) {
                    M5HAL_DIAG("script rejected offset=%zu reason=transfer-rx-limit rx_len=%u limit=%u", instr_at,
                               static_cast<unsigned>(rx_len.value), static_cast<unsigned>(limit));
                    offset = instr_at;
                    return remote_error_t::INVALID_ARGUMENT;
                }
            }
        } else if (opcode == static_cast<uint8_t>(bytecode::OpCode::BusStreamTransfer)) {
            // payload: [kind:1][bus_id:1][stream_id:1][meta_size:1][tx_len:4LE][rx_len:4LE][meta]
            // SPI TX preserves the command and CS scope only with a backend
            // that can resume one transfer as the decoder receives more Data.
            if (payload.size >= 12) {
                const auto kind   = static_cast<types::bus_kind_t>(payload.data[0]);
                const auto tx_len = detail::getU32(payload.data + 4);
                const auto rx_len = detail::getU32(payload.data + 8);
                if ((tx_len != 0 || rx_len != 0) && kind == types::bus_kind_t::I2C) {
                    offset = instr_at;
                    return remote_error_t::UNSUPPORTED;
                }
                if ((tx_len != 0 || rx_len != 0) && kind == types::bus_kind_t::SPI) {
                    const auto* accessor = _runner.spiStreamAccessor(payload.data[1]);
                    if (rx_len != 0 || accessor == nullptr || !spi::detail::DeferredTx::supported(accessor->getBus())) {
                        offset = instr_at;
                        return remote_error_t::UNSUPPORTED;
                    }
                }
            }
            // Any stream transfer that defers the response (tx or rx
            // pending) must be the script's last instruction: the deferred
            // Response carries only Report*, so response slots stored by a
            // later instruction would be silently dropped.
            if ((payload.size >= 8 && detail::getU32(payload.data + 4) > 0) ||
                (payload.size >= 12 && detail::getU32(payload.data + 8) > 0)) {
                stream_must_end = true;
            }
        }
    }
    return remote_error_t::OK;
}

Server::ExecOutcome Server::execute(data::ConstDataSpan script)
{
    ExecOutcome out;
    out.status = prescan(script, out.offset);
    if (error::isError(out.status)) {
        return out;
    }
    out.ran    = true;
    auto r     = _runner.run(script);
    out.status = r.has_value() ? remote_error_t::OK : r.error();
    return out;
}

result_t<remote_error_t> Server::processScript(data::ConstDataSpan script, data::Sink& dst)
{
    const ExecOutcome outcome = execute(script);
    if (_defer_current_response && error::isError(outcome.status)) {
        if (_pending_stream.active && _current_enc != nullptr) {
            auto c = completePendingStream(*_current_enc, outcome.status);
            if (!c.has_value()) {
                return m5::stl::make_unexpected(c.error());
            }
        }
        _defer_current_response = false;
    }
    if (_defer_current_response) {
        return outcome.status;
    }
    if (outcome.ran) {
        auto w = _runner.writeResponse(dst, outcome.status);
        if (!w.has_value()) {
            return m5::stl::make_unexpected(w.error());
        }
    } else {
        // Rejected before execution: a minimal response script carries
        // the policy error and the offending instruction's offset.
        bytecode::BytecodeEncoder enc{dst};
        auto e = enc.reportError(outcome.status, outcome.offset);
        if (e.has_value())
            e = enc.reportOutcome(bus::TransferResult<void>::failure(outcome.status, bus::EndState::NotRun));
        if (e.has_value()) {
            e = enc.end();
        }
        if (!e.has_value()) {
            return m5::stl::make_unexpected(e.error());
        }
    }
    return outcome.status;
}

}  // namespace m5::hal::v2::remote

#endif
