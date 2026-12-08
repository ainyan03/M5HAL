// SPDX-License-Identifier: MIT
#ifndef M5_HAL_VARIANTS_FRAMEWORKS_REMOTE_HAL_SPI_SPI_INL_
#define M5_HAL_VARIANTS_FRAMEWORKS_REMOTE_HAL_SPI_SPI_INL_

#include "spi.hpp"

#include "../../../../../hal/v2/bytecode/bytecode.hpp"
#include "../../../../../hal/v2/data/memory.hpp"
#include "../../../../../hal/v2/remote/remote.hpp"
#include "../../detail_helpers.hpp"
#include "../../remote_transfer.hpp"

namespace m5::hal::v2::spi {

result_t<void> Bus_remote::init(const IBusConfig& config)
{
    bus::BusLifecycle::Operation operation{*_lifecycle};
    if (!operation) {
        return m5::stl::make_unexpected(operation.error());
    }
    (void)config;
    if (_session == nullptr) {
        return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    }
    return {};
}

result_t<void> Bus_remote::beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    context.runtime.ending = bus::EndState::NotRun;
    const auto& cfg        = context.config;
    bus::BusLifecycle::Operation operation{*_lifecycle, bus::remainingTimeout(context.runtime, service::sharedNowUs())};
    if (!operation) return m5::stl::make_unexpected(operation.error());
    if (_session == nullptr) return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    remote::RemoteSessionHandle::Lease lease{*_session, bus::remainingTimeout(context.runtime, service::sharedNowUs())};
    if (!lease) return m5::stl::make_unexpected(lease.error());
    auto& session = lease.session();
    // The lock wait covers local acquisition only. Use the peer's internal
    // admission ceiling for the existing BusWait frame.
    const bus::Wait remaining{bus::WaitFor::ms(session.peerIntervalLimitMs())};
    auto response_timeout = remote::detail::remoteIntervalResponseTimeoutMs(remaining, session.peerIntervalLimitMs());
    if (!response_timeout.has_value()) return m5::stl::make_unexpected(response_timeout.error());
    uint8_t cfg_buf[bus::WireCodec<spi::MasterAccessConfig>::kSize];
    auto cfg_bytes = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto r = enc.configure(types::bus_kind_t::SPI, _bus_id, cfg_bytes);
    if (r.has_value()) r = enc.busWait(types::bus_kind_t::SPI, _bus_id, remaining);
    if (r.has_value()) r = enc.busBeginTransaction(types::bus_kind_t::SPI, _bus_id);
    if (r.has_value()) r = enc.end();
    if (!r.has_value()) return m5::stl::make_unexpected(r.error());
    const auto saved                = session.getConfig();
    auto request_cfg                = saved;
    request_cfg.response_timeout_ms = *response_timeout;
    session.setConfig(request_cfg);
    context.runtime.ending = bus::EndState::Unknown;
    auto requested         = session.request({script_buf, script.written()});
    session.setConfig(saved);
    if (session.lastRequestEnqueued()) context.runtime.noteRequestEnqueued();
    auto uncertain_begin = [&](error::error_t error) -> result_t<void> {
        _config_cache.invalidate();
        if (session.lastRequestEnqueued()) {
            _in_transaction              = true;
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = error;
        }
        return m5::stl::make_unexpected(error);
    };
    if (!requested.has_value()) return uncertain_begin(requested.error());
    bool authoritative = false;
    auto decoded       = remote::detail::decodeResponseOutcome(session.lastResponse(), context.runtime, &authoritative);
    if (!decoded.has_value()) {
        if (!authoritative) return uncertain_begin(decoded.error());
        if (context.runtime.ending == bus::EndState::Stuck) _in_transaction = true;
        _config_cache.invalidate();
        return decoded;
    }
    _in_transaction = true;
    _config_cache.rememberSent(&session, cfg_bytes);
    return {};
}

result_t<void> Bus_remote::recoverAccessBackend(const bus::OperationRuntime& runtime)
{
    // Resolve an ambiguous begin or end before a new peer transaction.
    auto cleanup = runtime;
    auto ended   = endRemoteTransaction(cleanup, true);
    return bus::detail::accessEndResult(bus::detail::observedEndOperation(
        ended.has_value() ? error::error_t::OK : ended.error(), cleanup.ending, cleanup.ending_error));
}

result_t<void> Bus_remote::endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    bus::OperationRuntime cleanup;
    cleanup.begin(service::sharedNowUs(), bus::WaitFor::ms(remote::kRemoteCleanupTimeoutMs), context.runtime.mode);
    auto ended = endRemoteTransaction(cleanup, context.runtime.peer_end.ending() == bus::EndState::Stuck);
    remote::detail::copyRemoteOutcome(cleanup, context.runtime);
    return ended;
}

result_t<void> Bus_remote::endRemoteTransaction(bus::OperationRuntime& runtime, bool recovering)
{
    runtime.ending = bus::EndState::NotRun;
    if (_session == nullptr || !_in_transaction) return {};
    // CS remains owned until a response proves release. Bound both locks
    // before entering the distributed cleanup RPC.
    bus::BusLifecycle::Operation operation{*_lifecycle, bus::remainingTimeout(runtime, service::sharedNowUs())};
    if (!operation) {
        runtime.ending       = bus::EndState::Stuck;
        runtime.ending_error = operation.error();
        return {};
    }
    remote::RemoteSessionHandle::Lease lease{*_session, bus::remainingTimeout(runtime, service::sharedNowUs())};
    if (!lease) {
        runtime.ending       = bus::EndState::Stuck;
        runtime.ending_error = lease.error();
        return {};
    }
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto encoded = enc.busEndTransaction(types::bus_kind_t::SPI, _bus_id);
    if (encoded.has_value()) encoded = enc.end();
    if (!encoded.has_value()) {
        runtime.ending       = bus::EndState::Stuck;
        runtime.ending_error = encoded.error();
        return {};
    }
    auto& session                   = lease.session();
    const auto saved                = session.getConfig();
    auto request_cfg                = saved;
    request_cfg.response_timeout_ms = remote::kRemoteCleanupTimeoutMs;
    session.setConfig(request_cfg);
    runtime.ending = bus::EndState::Unknown;
    auto requested = session.request({script_buf, script.written()});
    session.setConfig(saved);
    auto retain_transaction = [&](error::error_t error) -> result_t<void> {
        _config_cache.invalidate();
        runtime.ending       = bus::EndState::Stuck;
        runtime.ending_error = error;
        return {};
    };
    if (!requested.has_value()) return retain_transaction(requested.error());

    bool authoritative = false;
    auto decoded       = remote::detail::decodeResponseOutcome(session.lastResponse(), runtime, &authoritative);
    if (!authoritative) return retain_transaction(decoded.error());
    if (!decoded.has_value() && decoded.error() == error::error_t::BUSY && runtime.ending == bus::EndState::NotRun) {
        return retain_transaction(decoded.error());
    }

    if (runtime.ending != bus::EndState::Stuck) {
        _in_transaction = false;
    }
    if (!decoded.has_value()) {
        _config_cache.invalidate();
        // A duplicate end after a lost response can find that the peer
        // already closed the transaction. Its authoritative NotRun is safe.
        if (recovering && runtime.ending == bus::EndState::NotRun && runtime.ending_error == error::error_t::OK &&
            decoded.error() == error::error_t::INVALID_STATE)
            return {};
        return decoded;
    }
    return {};
}

result_t<void> Bus_remote::transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                           const spi::TransferDesc& desc, data::Source* src, size_t tx_len,
                                           data::Sink* dst, size_t rx_len)
{
    const auto& cfg = context.config;
    bus::BusLifecycle::Operation operation{*_lifecycle, remote::detail::localRequestLockMs(context.runtime)};
    if (!operation) {
        return m5::stl::make_unexpected(operation.error());
    }
    if (_session == nullptr || !_in_transaction || context.runtime.peer_end.ending() == bus::EndState::Stuck) {
        return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    }
    if ((tx_len != 0 && src == nullptr) || (rx_len != 0 && dst == nullptr)) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    uint8_t cfg_buf[bus::WireCodec<spi::MasterAccessConfig>::kSize];
    auto cfg_bytes     = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    const auto wire_ms = remote::detail::remoteSpiResponseTimeoutMs(cfg.freq, tx_len, rx_len, desc.command_bytes,
                                                                    desc.address_bytes, desc.dummy_cycles);
    result_t<bus::TransferTotals> r;
    if (rx_len == 0 && tx_len > remote::kMaxAtomicSPITx) {
        uint8_t meta[15];
        r = remote::remoteTransferWire(_session, types::bus_kind_t::SPI, _bus_id, cfg_bytes, encodeSpiMeta(meta, desc),
                                       src, tx_len, nullptr, 0, wire_ms, &_config_cache, &context.runtime);
        if (context.runtime.ending == bus::EndState::Released) {
            _in_transaction = false;
        }
        if (r.has_value() && r->tx != tx_len) {
            _config_cache.invalidate();
            if (context.runtime.ending == bus::EndState::Unknown) {
                context.runtime.peer_end =
                    bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, error::error_t::PROTOCOL_ERROR);
            }
            return m5::stl::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
    } else {
        r = remote::remoteAtomicTransferWire(_session, _bus_id, cfg_bytes, desc, src, tx_len, dst, rx_len, wire_ms,
                                             &_config_cache, &context.runtime);
    }
    if (!r.has_value()) {
        return m5::stl::make_unexpected(r.error());
    }
    _last_totals = r.value();
    return {};
}

result_t<bus::TransferTotals> Bus_remote::waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    bus::BusLifecycle::Operation operation{*_lifecycle};
    if (!operation) {
        return m5::stl::make_unexpected(operation.error());
    }
    (void)context;
    auto totals  = _last_totals;
    _last_totals = bus::TransferTotals{};
    return totals;
}

bool Bus_remote::transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    bus::BusLifecycle::Operation operation{*_lifecycle, 0};
    if (!operation) {
        return false;
    }
    (void)context;
    return false;
}

data::ConstDataSpan Bus_remote::encodeSpiMeta(uint8_t* buf, const spi::TransferDesc& desc)
{
    buf[0]  = static_cast<uint8_t>((desc.dc_level_valid ? 0x01 : 0x00) | (desc.dc_level ? 0x02 : 0x00));
    buf[1]  = static_cast<uint8_t>(desc.command_dc_level);
    buf[2]  = static_cast<uint8_t>(desc.address_dc_level);
    buf[3]  = static_cast<uint8_t>(desc.data_dc_level);
    buf[4]  = static_cast<uint8_t>(desc.command & 0xFF);
    buf[5]  = static_cast<uint8_t>((desc.command >> 8) & 0xFF);
    buf[6]  = static_cast<uint8_t>((desc.command >> 16) & 0xFF);
    buf[7]  = static_cast<uint8_t>((desc.command >> 24) & 0xFF);
    buf[8]  = static_cast<uint8_t>(desc.address & 0xFF);
    buf[9]  = static_cast<uint8_t>((desc.address >> 8) & 0xFF);
    buf[10] = static_cast<uint8_t>((desc.address >> 16) & 0xFF);
    buf[11] = static_cast<uint8_t>((desc.address >> 24) & 0xFF);
    buf[12] = desc.command_bytes;
    buf[13] = desc.address_bytes;
    buf[14] = desc.dummy_cycles;
    return {buf, 15};
}

}  // namespace m5::hal::v2::spi

#endif  // M5_HAL_VARIANTS_FRAMEWORKS_REMOTE_HAL_SPI_SPI_INL_
