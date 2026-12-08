// SPDX-License-Identifier: MIT
#ifndef M5_HAL_UART_BUS_STREAMING_INL_
#define M5_HAL_UART_BUS_STREAMING_INL_

#include "bus_streaming.hpp"

#include "../bus/transfer_drain.hpp"

#include <utility>

namespace m5::hal::v2::uart {

result_t<size_t> Bus_streaming::completeWrite(result_t<size_t>&& accepted, error::error_t completion_error)
{
    if (!accepted.has_value() || accepted.value() > 0 || !error::isError(completion_error)) {
        return std::move(accepted);
    }
    return m5::stl::make_unexpected(completion_error);
}

result_t<size_t> Bus_streaming::writeBackend(bus::OperationContext<AccessConfig>& context, data::Source* src,
                                             size_t len)
{
    const auto& cfg = context.config;
    auto drained =
        bus::drainSourceStreaming(src, len, [&](data::ConstDataSpan span, size_t) -> result_t<bus::StreamChunkOutcome> {
            auto w = rawWrite(span.data, span.size, cfg.write_timeout_ms);
            if (!w.has_value()) {
                return m5::stl::make_unexpected(w.error());
            }
            // A partial raw write is not a stop: the next chunk waits its own
            // write_timeout_ms for send-buffer space, and a genuinely full
            // transport reports 0 on that attempt, which ends the drain.
            return bus::StreamChunkOutcome{w.value(), false};
        });
    context.runtime.transfer_progress = drained.sent;
    return drained.publicResult();
}

result_t<size_t> Bus_streaming::readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len)
{
    const auto& cfg                   = context.config;
    auto drained                      = bus::drainSinkStreaming(_rx_state, *localResources().memory, dst, len,
                                                                [&](data::DataSpan span, size_t done) -> result_t<bus::StreamChunkOutcome> {
                                               const uint32_t timeout =
                                                   (done == 0) ? cfg.first_byte_timeout_ms : cfg.inter_byte_timeout_ms;
                                               auto r = rawRead(span.data, span.size, timeout);
                                               if (!r.has_value()) {
                                                   return m5::stl::make_unexpected(r.error());
                                               }
                                               return bus::StreamChunkOutcome{r.value(), false};
                                           });
    context.runtime.transfer_progress = drained.committed;
    return drained.publicResult();
}

result_t<size_t> Bus_streaming::readableBytesBackend(bus::OperationContext<AccessConfig>& context)
{
    (void)context;
    auto readable = rawReadableBytes();
    if (!readable.has_value()) {
        return readable;
    }
    const size_t pending = _rx_state.pendingBytes();
    return readable.value() > static_cast<size_t>(-1) - pending ? static_cast<size_t>(-1) : readable.value() + pending;
}

}  // namespace m5::hal::v2::uart

#endif  // M5_HAL_UART_BUS_STREAMING_INL_
