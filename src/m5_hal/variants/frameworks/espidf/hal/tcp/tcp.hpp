// SPDX-License-Identifier: MIT
#ifndef M5_HAL_VARIANTS_FRAMEWORKS_ESPIDF_HAL_TCP_TCP_HPP
#define M5_HAL_VARIANTS_FRAMEWORKS_ESPIDF_HAL_TCP_TCP_HPP

// TCP transport for the remote bus on ESP-IDF / arduino-esp32. The
// stream / listener bodies (including client `connect`) are the shared
// BSD-socket variant (bsd/hal/tcp/bsd_tcp.hpp); lwIP serves the BSD API
// through the ESP-IDF VFS, so the SAME implementation backs both the
// espidf and the arduino-esp32 framework — the framework difference is
// the WiFi bring-up, which is example responsibility (spec/design/remote.md).
//
// WiFi credentials / network bring-up never enter the HAL.

#if defined(ESP_PLATFORM) && __has_include(<sys/socket.h>)

#include "../../../bsd/hal/tcp/bsd_tcp.hpp"

namespace m5::variants::frameworks::espidf::hal::v2::tcp {

using namespace ::m5::hal::v2;

using TcpStream   = ::m5::hal::v2::detail::BsdTcpStream;
using TcpListener = ::m5::hal::v2::detail::BsdTcpListener;

}  // namespace m5::variants::frameworks::espidf::hal::v2::tcp

#endif  // ESP_PLATFORM && <sys/socket.h>

#endif
