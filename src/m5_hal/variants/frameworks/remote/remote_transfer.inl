// SPDX-License-Identifier: MIT
#ifndef M5_HAL_VARIANTS_FRAMEWORKS_REMOTE_REMOTE_TRANSFER_INL_
#define M5_HAL_VARIANTS_FRAMEWORKS_REMOTE_REMOTE_TRANSFER_INL_

#include "remote_transfer.hpp"

#include "../../../hal/v2/data/limited.hpp"
#include "../../../hal/v2/data/memory.hpp"
#include "../../../hal/v2/remote/remote.hpp"
#include "detail_helpers.hpp"

#include <algorithm>

#include <optional>

namespace m5::hal::v2::remote {

namespace detail {

inline result_t<void> gatherAtomicSource(data::Source* src, size_t len, data::DataSpan dst)
{
    if (len == 0) {
        return {};
    }
    if (src == nullptr || dst.data == nullptr || dst.size < len) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    size_t at = 0;
    while (at < len) {
        auto peeked = src->peek(len - at);
        if (!peeked.has_value()) {
            return m5::stl::make_unexpected(peeked.error());
        }
        const size_t n = std::min(peeked->size, len - at);
        if (n == 0) {
            if (src->closed() || src->eof()) {
                return m5::stl::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
            }
            return m5::stl::make_unexpected(error::error_t::WOULD_BLOCK);
        }
        ::memcpy(dst.data + at, peeked->data, n);
        auto advanced = src->advance(n);
        if (!advanced.has_value()) {
            return m5::stl::make_unexpected(advanced.error());
        }
        at += n;
    }
    return {};
}

inline result_t<void> scatterAtomicResult(data::ConstDataSpan src, data::Sink* dst)
{
    if (src.size == 0) {
        return {};
    }
    if (dst == nullptr) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    size_t at = 0;
    while (at < src.size) {
        auto reserved = dst->reserve(src.size - at);
        if (!reserved.has_value()) {
            return m5::stl::make_unexpected(reserved.error());
        }
        const size_t n = std::min(reserved->size, src.size - at);
        if (n == 0) {
            return m5::stl::make_unexpected(dst->closed() ? error::error_t::CLOSED : error::error_t::BUFFER_OVERFLOW);
        }
        ::memcpy(reserved->data, src.data + at, n);
        auto committed  = dst->commit(n);
        size_t accepted = committed.has_value() ? n : std::min(n, dst->partialCommitAccepted());
        at += accepted;
        if (!committed.has_value()) {
            return m5::stl::make_unexpected(committed.error());
        }
    }
    return {};
}

inline result_t<void> sendPendingConfig(RemoteSession& session, types::bus_kind_t kind, uint8_t bus_id,
                                        data::ConstDataSpan cfg_bytes, RemoteConfigCache* cache,
                                        bus::OperationRuntime* interval)
{
    const data::ConstDataSpan pending = cache == nullptr ? cfg_bytes : cache->pending(&session, cfg_bytes);
    if (pending.size == 0) {
        return {};
    }
    uint8_t script_buf[kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto encoded = enc.configure(kind, bus_id, pending);
    if (encoded.has_value()) {
        encoded = enc.end();
    }
    if (!encoded.has_value()) {
        return m5::stl::make_unexpected(encoded.error());
    }
    if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs()))
        return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
    auto requested = session.request({script_buf, script.written()});
    if (interval != nullptr && session.lastRequestEnqueued()) interval->noteRequestEnqueued();
    if (!requested.has_value()) {
        if (cache != nullptr) {
            cache->invalidate();
        }
        return m5::stl::make_unexpected(requested.error());
    }
    auto decoded = decodeResponseStatus(session.lastResponse());
    if (!decoded.has_value()) {
        if (cache != nullptr) {
            cache->invalidate();
        }
        return m5::stl::make_unexpected(decoded.error());
    }
    if (cache != nullptr) {
        cache->rememberSent(&session, pending);
    }
    return {};
}

template <typename Desc>
result_t<bus::TransferTotals> remoteAtomicTransferWireImpl(
    const std::shared_ptr<RemoteSessionHandle>& handle, types::bus_kind_t kind, uint8_t bus_id,
    data::ConstDataSpan cfg_bytes, const Desc& desc, data::Source* src, size_t tx_len, size_t tx_limit, data::Sink* dst,
    size_t rx_len, uint32_t timeout_ms, RemoteConfigCache* config_cache, bus::OperationRuntime* interval)
{
    if (!handle) {
        return m5::stl::make_unexpected(error::error_t::CLOSED);
    }
    if (tx_len > tx_limit || rx_len > kMaxTransferRx) {
        return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if ((tx_len != 0 && src == nullptr) || (rx_len != 0 && dst == nullptr)) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    auto remaining = [&]() -> bus::Wait {
        if (interval != nullptr) return bus::remainingWait(*interval, service::sharedNowUs());
        if (timeout_ms == types::TIMEOUT_FOREVER) return bus::WaitForever{};
        return bus::WaitFor::ms(timeout_ms);
    };
    auto admission = remaining();
    if (!admission.forever() && admission.microseconds() == 0)
        return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
    if (!bus::detail::waitFitsMilliseconds(admission)) return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    const auto lock_ms = interval == nullptr ? bus::detail::waitMilliseconds(admission) : localRequestLockMs(*interval);
    RemoteSessionHandle::Lease lease{*handle, lock_ms};
    if (!lease) {
        return m5::stl::make_unexpected(lease.error());
    }

    if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs())) {
        return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }

    uint8_t tx_buf[kMaxAtomicI2CTxBase];
    auto gathered = gatherAtomicSource(src, tx_len, {tx_buf, sizeof(tx_buf)});
    if (!gathered.has_value()) {
        return m5::stl::make_unexpected(gathered.error());
    }

    RemoteSession& session                = lease.session();
    const RemoteSession::Config saved_cfg = session.getConfig();
    RemoteSession::Config transfer_cfg    = saved_cfg;
    auto first_timeout                    = remoteIntervalResponseTimeoutMs(remaining(), session.peerIntervalLimitMs());
    if (!first_timeout.has_value()) return m5::stl::make_unexpected(first_timeout.error());
    transfer_cfg.response_timeout_ms = *first_timeout;
    session.setConfig(transfer_cfg);

    auto configured = sendPendingConfig(session, kind, bus_id, cfg_bytes, config_cache, interval);
    if (!configured.has_value()) {
        session.setConfig(saved_cfg);
        return m5::stl::make_unexpected(configured.error());
    }

    uint8_t script_buf[kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    const auto current = remaining();
    if (!current.forever() && current.microseconds() == 0) {
        session.setConfig(saved_cfg);
        return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    auto response_timeout = remoteIntervalResponseTimeoutMs(current, session.peerIntervalLimitMs());
    if (!response_timeout.has_value()) {
        session.setConfig(saved_cfg);
        return m5::stl::make_unexpected(response_timeout.error());
    }
    transfer_cfg.response_timeout_ms =
        interval == nullptr ? *response_timeout
                            : detail::clampBelowForever(detail::saturatingAddU32(*response_timeout, timeout_ms));
    session.setConfig(transfer_cfg);
    auto encoded = enc.busWait(kind, bus_id, current);
    if (encoded.has_value()) encoded = enc.transfer(bus_id, desc, {tx_buf, tx_len}, rx_len, kDefaultStoreId);
    if (encoded.has_value()) {
        encoded = enc.end();
    }
    if (!encoded.has_value()) {
        session.setConfig(saved_cfg);
        return m5::stl::make_unexpected(encoded.error());
    }

    if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs())) {
        session.setConfig(saved_cfg);
        return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    if (interval != nullptr) interval->ending = bus::EndState::Unknown;
    auto requested = session.request({script_buf, script.written()});
    bytecode::BytecodeRunner response_runner{memory::defaultAllocator()};
    response_runner.setReceiveOnly(true);
    auto decoded = response_runner.run(session.lastResponse());
    session.setConfig(saved_cfg);
    if (!requested.has_value()) {
        if (config_cache != nullptr) {
            config_cache->invalidate();
        }
        return m5::stl::make_unexpected(requested.error());
    }
    if (!decoded.has_value()) {
        if (config_cache != nullptr) {
            config_cache->invalidate();
        }
        return m5::stl::make_unexpected(decoded.error());
    }

    if (!response_runner.outcomeReported() || !response_runner.statusReported()) {
        if (config_cache != nullptr) config_cache->invalidate();
        return m5::stl::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    const auto& outcome = response_runner.reportedOutcome();
    if (interval != nullptr) {
        interval->ending       = outcome.ending();
        interval->ending_error = outcome.endingError();
        interval->stage        = outcome.stage();
    }
    if (error::isError(outcome.operation())) return m5::stl::make_unexpected(outcome.operation());

    const auto received = response_runner.storedData(kDefaultStoreId);
    if (received.size > rx_len) {
        if (config_cache != nullptr) {
            config_cache->invalidate();
        }
        return m5::stl::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    auto scattered = scatterAtomicResult(received, dst);
    if (!scattered.has_value()) {
        return m5::stl::make_unexpected(scattered.error());
    }
    return bus::TransferTotals{tx_len, received.size};
}

}  // namespace detail

result_t<bus::TransferTotals> remoteAtomicTransferWire(const std::shared_ptr<RemoteSessionHandle>& handle,
                                                       uint8_t bus_id, data::ConstDataSpan cfg_bytes,
                                                       const i2c::TransferDesc& desc, data::Source* src, size_t tx_len,
                                                       data::Sink* dst, size_t rx_len, uint32_t timeout_ms,
                                                       RemoteConfigCache* config_cache, bus::OperationRuntime* interval)
{
    if (desc.prefix_len > i2c::TransferDesc::PREFIX_CAPACITY || desc.prefix_len > kMaxAtomicI2CTxBase) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return detail::remoteAtomicTransferWireImpl(handle, types::bus_kind_t::I2C, bus_id, cfg_bytes, desc, src, tx_len,
                                                kMaxAtomicI2CTxBase - desc.prefix_len, dst, rx_len, timeout_ms,
                                                config_cache, interval);
}

result_t<bus::TransferTotals> remoteAtomicTransferWire(const std::shared_ptr<RemoteSessionHandle>& handle,
                                                       uint8_t bus_id, data::ConstDataSpan cfg_bytes,
                                                       const spi::TransferDesc& desc, data::Source* src, size_t tx_len,
                                                       data::Sink* dst, size_t rx_len, uint32_t timeout_ms,
                                                       RemoteConfigCache* config_cache, bus::OperationRuntime* interval)
{
    return detail::remoteAtomicTransferWireImpl(handle, types::bus_kind_t::SPI, bus_id, cfg_bytes, desc, src, tx_len,
                                                kMaxAtomicSPITx, dst, rx_len, timeout_ms, config_cache, interval);
}

static result_t<bus::TransferTotals> remoteTransferWireChunk(
    const std::shared_ptr<RemoteSessionHandle>& handle, types::bus_kind_t kind, uint8_t bus_id,
    data::ConstDataSpan cfg_bytes, data::ConstDataSpan meta, data::Source* src, size_t tx_len, data::Sink* dst,
    size_t rx_len, uint32_t timeout_ms, RemoteConfigCache* config_cache, bus::OperationRuntime* interval,
    std::optional<bus::TransferTotals>* confirmed_totals = nullptr)
{
    if (!handle) {
        return m5::stl::make_unexpected(error::error_t::CLOSED);
    }
    if (tx_len > 0xFFFFFFFFu || rx_len > 0xFFFFFFFFu) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    data::LimitedSource limited_src{src, tx_len};
    data::Source* attach_src = nullptr;
    if (tx_len > 0) {
        attach_src = &limited_src;
    }
    data::Sink* attach_dst = nullptr;
    if (rx_len > 0) {
        attach_dst = dst;
    }

    auto remaining = [&]() -> bus::Wait {
        if (interval != nullptr) return bus::remainingWait(*interval, service::sharedNowUs());
        if (timeout_ms == types::TIMEOUT_FOREVER) return bus::WaitForever{};
        return bus::WaitFor::ms(timeout_ms);
    };
    const auto admission = remaining();
    if (!admission.forever() && admission.microseconds() == 0)
        return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
    if (!bus::detail::waitFitsMilliseconds(admission)) return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    const auto lock_ms =
        interval == nullptr ? bus::detail::waitMilliseconds(admission) : detail::localRequestLockMs(*interval);
    RemoteSessionHandle::Lease lease{*handle, lock_ms};
    if (!lease) {
        return m5::stl::make_unexpected(lease.error());
    }
    RemoteSession* session  = &lease.session();
    const uint8_t stream_id = session->attachStream(attach_src, attach_dst);
    if (stream_id == 0xFF) {
        return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }

    uint8_t script_buf[kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};

    const data::ConstDataSpan pending_cfg =
        config_cache == nullptr ? cfg_bytes : config_cache->pending(session, cfg_bytes);
    result_t<void> r;
    if (pending_cfg.size != 0) {
        r = enc.configure(kind, bus_id, pending_cfg);
    }
    if (r.has_value()) r = enc.busWait(kind, bus_id, remaining());
    if (r.has_value()) {
        r = enc.streamTransfer(kind, bus_id, stream_id, static_cast<uint32_t>(tx_len), static_cast<uint32_t>(rx_len),
                               meta);
    }
    if (r.has_value()) {
        r = enc.end();
    }
    if (!r.has_value()) {
        session->detachStream(stream_id);
        return m5::stl::make_unexpected(r.error());
    }

    if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs())) {
        session->detachStream(stream_id);
        return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    const RemoteSession::Config saved_cfg = session->getConfig();
    RemoteSession::Config transfer_cfg    = saved_cfg;
    auto response_timeout = detail::remoteIntervalResponseTimeoutMs(remaining(), session->peerIntervalLimitMs());
    if (!response_timeout.has_value()) {
        session->detachStream(stream_id);
        return m5::stl::make_unexpected(response_timeout.error());
    }
    transfer_cfg.response_timeout_ms =
        interval == nullptr ? *response_timeout
                            : detail::clampBelowForever(detail::saturatingAddU32(*response_timeout, timeout_ms));
    const bool spi_tx = kind == types::bus_kind_t::SPI && tx_len != 0 && rx_len == 0;
    if (spi_tx) {
        // Let the peer's stream-idle timer finish cleanup even when the
        // caller's Source runs out. The paced request extends this budget
        // while it is still writing Data into the transport.
        transfer_cfg.response_timeout_ms =
            detail::clampBelowForever(std::max(transfer_cfg.response_timeout_ms, saved_cfg.stream_quarantine_ms));
    }
    session->setConfig(transfer_cfg);

    uint8_t seq = 0;
    if (interval != nullptr) interval->ending = bus::EndState::Unknown;
    auto req            = session->request({script_buf, script.written()}, &seq, spi_tx ? &limited_src : nullptr);
    const bool enqueued = session->lastRequestEnqueued();
    if (interval != nullptr && enqueued) interval->noteRequestEnqueued();
    // Any failure after the Request frame left the local encoder queue
    // (session->lastRequestEnqueued()) is ambiguous, not just a response
    // timeout: a post-enqueue pump error (e.g. a wire read failure while
    // awaiting the Response) looks identical to the device from a timeout —
    // the script may already be executing or the Data stream still open —
    // so it gets the same treatment. Only a failure *before* enqueue (the
    // script never left this host) is provably safe to free immediately.
    // Success also means a terminal frame was observed, so detach is safe
    // there too. See RemoteSession::quarantineStream() /
    // spec/design/remote.md §timeout / resync.
    if (!req.has_value() && enqueued) {
        session->quarantineStream(stream_id, seq);
    } else {
        session->detachStream(stream_id);
    }
    session->setConfig(saved_cfg);

    auto uncertain = [&](error::error_t err) -> result_t<bus::TransferTotals> {
        if (spi_tx && enqueued) {
            // The peer may already have ended the enclosing Access. Keep
            // End available, but fence further data until it is resolved.
            if (interval != nullptr) {
                interval->peer_end = bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, err);
            }
            if (config_cache != nullptr) config_cache->invalidate();
        }
        return m5::stl::make_unexpected(err);
    };
    if (!req.has_value()) {
        if (!spi_tx && config_cache != nullptr) {
            config_cache->invalidate();
        }
        return uncertain(req.error());
    }
    bytecode::BytecodeRunner response_runner{memory::defaultAllocator()};
    response_runner.setReceiveOnly(true);
    auto chk = response_runner.run(session->lastResponse());
    if (!chk.has_value()) return uncertain(chk.error());
    if (!response_runner.outcomeReported() || !response_runner.statusReported())
        return uncertain(error::error_t::PROTOCOL_ERROR);
    const auto& outcome = response_runner.reportedOutcome();
    if (interval != nullptr) {
        interval->ending       = outcome.ending();
        interval->ending_error = outcome.endingError();
        interval->stage        = outcome.stage();
        // Streaming peers close their own Access for each request. Retain
        // that cleanup failure until the client closes its logical Access.
        const auto ended = bus::detail::observedEnd(error::error_t::OK, outcome.ending(), outcome.endingError());
        if (!bus::detail::accessEndResult(ended).has_value()) {
            interval->peer_end = bus::detail::combineEndResults(interval->peer_end, ended);
        }
    }
    // Older peers may report cleanup as a script error and omit the received
    // data or totals. Their error remains authoritative for that response.
    const auto status    = response_runner.reportedStatus();
    const auto operation = interval == nullptr                   ? bus::detail::foldTransferError(outcome)
                           : error::isError(outcome.operation()) ? outcome.operation()
                                                                 : status;
    const auto stored    = response_runner.storedData(kDefaultStoreId);
    auto totals          = detail::decodeStreamTotals(stored, {tx_len, rx_len}, !error::isError(operation));
    if (!totals.has_value()) {
        if (config_cache != nullptr) config_cache->invalidate();
        if (spi_tx && outcome.ending() == bus::EndState::Unknown) return uncertain(totals.error());
        return totals;
    }
    if (confirmed_totals != nullptr && stored.size == 8) *confirmed_totals = *totals;
    if (error::isError(operation)) {
        if (spi_tx && outcome.ending() == bus::EndState::Unknown) return uncertain(operation);
        // Prescan rejects the whole script; the enclosing SPI Access still
        // has the configuration confirmed by its Begin.
        const bool rejected_in_prescan = spi_tx && pending_cfg.size == 0 && operation == error::error_t::UNSUPPORTED &&
                                         outcome.ending() == bus::EndState::NotRun;
        if (config_cache != nullptr && !rejected_in_prescan) config_cache->invalidate();
        return m5::stl::make_unexpected(operation);
    }
    if (pending_cfg.size != 0 && config_cache != nullptr) {
        config_cache->rememberSent(session, pending_cfg);
    }
    return totals;
}

result_t<bus::TransferTotals> remoteTransferWire(const std::shared_ptr<RemoteSessionHandle>& handle,
                                                 types::bus_kind_t kind, uint8_t bus_id, data::ConstDataSpan cfg_bytes,
                                                 data::ConstDataSpan meta, data::Source* src, size_t tx_len,
                                                 data::Sink* dst, size_t rx_len, uint32_t timeout_ms,
                                                 RemoteConfigCache* config_cache, bus::OperationRuntime* interval)
{
    if (kind != types::bus_kind_t::UART || tx_len == 0) {
        return remoteTransferWireChunk(handle, kind, bus_id, cfg_bytes, meta, src, tx_len, dst, rx_len, timeout_ms,
                                       config_cache, interval);
    }
    if (!handle) return m5::stl::make_unexpected(error::error_t::CLOSED);
    if (src == nullptr || tx_len > UINT32_MAX || rx_len > UINT32_MAX)
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);

    // The mux consumes its Source once Data is framed, ahead of physical
    // acceptance. Offer one stable peek span at a time and advance the
    // caller's Source only by the count acknowledged by the peer.
    bus::TransferTotals totals{};
    while (totals.tx < tx_len) {
        const auto left = tx_len - totals.tx;
        auto peeked     = src->peek(left);
        if (!peeked.has_value()) return m5::stl::make_unexpected(peeked.error());
        const auto span = peeked->first(left);
        if (span.size == 0) break;
        data::MemorySource staged{span};
        const auto want_rx = span.size == left ? rx_len : 0;
        std::optional<bus::TransferTotals> confirmed;
        auto sent = remoteTransferWireChunk(handle, kind, bus_id, cfg_bytes, meta, &staged, span.size, dst, want_rx,
                                            timeout_ms, config_cache, interval, &confirmed);
        if (sent.has_value()) confirmed = *sent;
        if (confirmed) {
            totals.tx += confirmed->tx;
            totals.rx += confirmed->rx;
            if (interval != nullptr) interval->transfer_progress = totals.tx;
            if (confirmed->tx != 0) {
                auto advanced = src->advance(confirmed->tx);
                if (!advanced.has_value()) return m5::stl::make_unexpected(advanced.error());
            }
        }
        if (!sent.has_value()) {
            if (sent.error() == error::error_t::TIMEOUT_ERROR && confirmed && totals.tx != 0) break;
            return m5::stl::make_unexpected(sent.error());
        }
        if (sent->tx < span.size || (interval != nullptr && (interval->ending == bus::EndState::Stuck ||
                                                             error::isError(interval->ending_error))))
            break;
    }
    return totals;
}

result_t<bus::TransferTotals> remoteTransferWire(RemoteSession* session, types::bus_kind_t kind, uint8_t bus_id,
                                                 data::ConstDataSpan cfg_bytes, data::ConstDataSpan meta,
                                                 data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len,
                                                 uint32_t timeout_ms, RemoteConfigCache* config_cache,
                                                 bus::OperationRuntime* interval)
{
    if (session == nullptr) {
        return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto handle = makeBorrowedSessionHandle(*session);
    if (!handle) {
        return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    return remoteTransferWire(handle, kind, bus_id, cfg_bytes, meta, src, tx_len, dst, rx_len, timeout_ms, config_cache,
                              interval);
}

}  // namespace m5::hal::v2::remote

#endif  // M5_HAL_VARIANTS_FRAMEWORKS_REMOTE_REMOTE_TRANSFER_INL_
