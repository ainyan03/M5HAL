// SPDX-License-Identifier: MIT
#ifndef M5_HAL_DIAG_HPP
#define M5_HAL_DIAG_HPP

// M5HAL_DIAG — opt-in event-trace macro for M5HAL.
// Independent of M5HAL_ASSERT (contract violations): this is a
// developer-facing trace for following the shape of a run (state
// transitions, retries, ...), never a correctness signal. Gated by
// the build flag M5HAL_CONFIG_DIAG (default 0); when off the macro
// does not evaluate its arguments, so a disabled call site costs
// nothing (no format string, no argument evaluation, no call).
// Output format matches M5HAL_ASSERT's shape (see assert.hpp):
//     [D][file:line] func(): msg
//
// Route the default trace through console so a remote server stays quiet
// until the application enables output. An explicit diagnostic sink can
// still opt in independently for targets that provide a separate channel.

#include <atomic>
#include <cstdarg>

#ifndef M5HAL_CONFIG_DIAG
#define M5HAL_CONFIG_DIAG 0
#endif

namespace m5::hal::v2::diag {

// A sink receives one diagnostic event synchronously with unformatted
// arguments. The caller may hold bus or access locks. Do not access the
// emitting bus or wait for another task to do so.
using sink_t = void (*)(const char* file, int line, const char* func, const char* fmt, va_list ap);

namespace detail {

inline std::atomic<sink_t>& sinkSlot()
{
    static std::atomic<sink_t> sink{nullptr};
    return sink;
}

void defaultSink(const char* file, int line, const char* func, const char* fmt, va_list ap);

}  // namespace detail

// Install a diagnostic sink. Passing nullptr restores the console output.
inline void setSink(sink_t sink)
{
    detail::sinkSlot().store(sink, std::memory_order_release);
}

}  // namespace m5::hal::v2::diag

namespace m5::hal::v2::detail {

// Format and dispatch one diagnostic event to the current sink
// (installed sink, or the console output when none is set).
// Always compiled regardless of M5HAL_CONFIG_DIAG (only the
// M5HAL_DIAG macro expansion is gated) so tests can call this
// directly without rebuilding with the flag on.
inline void diagLog(const char* file, int line, const char* func, const char* fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    auto sink = ::m5::hal::v2::diag::detail::sinkSlot().load(std::memory_order_acquire);
    if (sink != nullptr) {
        sink(file, line, func, fmt, ap);
    } else {
        ::m5::hal::v2::diag::detail::defaultSink(file, line, func, fmt, ap);
    }
    va_end(ap);
}

}  // namespace m5::hal::v2::detail

// Opt-in event trace. When M5HAL_CONFIG_DIAG is 0 (default), this is a
// no-op and none of the arguments are evaluated.
//   Example: M5HAL_DIAG("retry %u/%u", attempt, max_attempts);
#if M5HAL_CONFIG_DIAG
#define M5HAL_DIAG(...) ::m5::hal::v2::detail::diagLog(__FILE__, __LINE__, __func__, __VA_ARGS__)
#else
#define M5HAL_DIAG(...) ((void)0)
#endif

#endif
