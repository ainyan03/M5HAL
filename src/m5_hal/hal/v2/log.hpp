// SPDX-License-Identifier: MIT
#ifndef M5_HAL_LOG_HPP_
#define M5_HAL_LOG_HPP_

#include <cstddef>
#include <cstdint>

#ifndef M5HAL_CONFIG_LOG_LEVEL
#define M5HAL_CONFIG_LOG_LEVEL 3
#endif

#ifndef M5HAL_CONFIG_LOG_LOCATION
#define M5HAL_CONFIG_LOG_LOCATION 0
#endif

/*! @namespace m5::hal::v2::log
    @brief Level filtering and record handling for the M5HAL logging macros. */
namespace m5::hal::v2::log {

/*! @brief Log levels in increasing order of verbosity. */
enum class Level : uint8_t {
    None,     ///< Disable all log levels.
    Error,    ///< Failures that warrant attention.
    Warn,     ///< Degraded or unexpected conditions.
    Info,     ///< Normal progress and state.
    Debug,    ///< Details for diagnosis.
    Verbose,  ///< The most detailed output.
};

static_assert(M5HAL_CONFIG_LOG_LEVEL >= 0 && M5HAL_CONFIG_LOG_LEVEL <= 5, "Log level must be in the range 0..5");

/*! @brief Borrowed log record before default line formatting. */
struct Record {
    Level level;          ///< Severity of the message.
    const char* tag;      ///< NUL-terminated source tag.
    const char* message;  ///< Formatted message, with a NUL at index size.
    size_t size;          ///< Message length, including any embedded NUL bytes.
    const char* file;     ///< Source file when location capture is enabled, otherwise nullptr.
    int line;             ///< Source line when location capture is enabled, otherwise zero.
};

/*! @brief Record callback invoked outside the logging infrastructure's locks.
    The caller may hold bus or access locks. Do not access the emitting bus
    or wait for another task to do so. Record data is borrowed for the call. */
using RecordHandler = void (*)(const Record& record, void* context);

/*! @brief Set the runtime verbosity within the levels compiled into the caller. */
void setLevel(Level level);
/*! @brief Get the requested runtime verbosity. */
Level level();
/*! @brief Use a custom record callback and borrowed context, or restore the default with nullptr.
    @note ESP FreeRTOS ignores this call from an ISR or while the scheduler is
          inactive. With a stub mutex, configure and emit logs from one task. */
void setRecordHandler(RecordHandler handler, void* context = nullptr);

namespace detail {
bool enabled(Level level);
#if defined(__GNUC__) || defined(__clang__)
__attribute__((format(printf, 5, 6)))
#endif
bool emit(Level level, const char* file, int line, const char* tag, const char* format, ...);
}  // namespace detail

}  // namespace m5::hal::v2::log

#if M5HAL_CONFIG_LOG_LOCATION
#define M5HAL_DETAIL_LOG_LOCATION __FILE__, __LINE__
#else
#define M5HAL_DETAIL_LOG_LOCATION nullptr, 0
#endif

#define M5HAL_DETAIL_TRY_LOG(LEVEL, ...)                                             \
    (static_cast<int>(::m5::hal::v2::log::Level::LEVEL) <= M5HAL_CONFIG_LOG_LEVEL && \
     ::m5::hal::v2::log::detail::enabled(::m5::hal::v2::log::Level::LEVEL) &&        \
     ::m5::hal::v2::log::detail::emit(::m5::hal::v2::log::Level::LEVEL, M5HAL_DETAIL_LOG_LOCATION, __VA_ARGS__))

#define M5HAL_DETAIL_LOG(LEVEL, ...)                    \
    do {                                                \
        (void)M5HAL_DETAIL_TRY_LOG(LEVEL, __VA_ARGS__); \
    } while (0)

#define M5HAL_LOGE(...) M5HAL_DETAIL_LOG(Error, __VA_ARGS__)
#define M5HAL_LOGW(...) M5HAL_DETAIL_LOG(Warn, __VA_ARGS__)
#define M5HAL_LOGI(...) M5HAL_DETAIL_LOG(Info, __VA_ARGS__)
#define M5HAL_LOGD(...) M5HAL_DETAIL_LOG(Debug, __VA_ARGS__)
#define M5HAL_LOGV(...) M5HAL_DETAIL_LOG(Verbose, __VA_ARGS__)

#endif
