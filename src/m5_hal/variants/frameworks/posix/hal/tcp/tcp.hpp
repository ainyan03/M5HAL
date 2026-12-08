// SPDX-License-Identifier: MIT
#ifndef M5_HAL_VARIANTS_FRAMEWORKS_POSIX_HAL_TCP_TCP_HPP
#define M5_HAL_VARIANTS_FRAMEWORKS_POSIX_HAL_TCP_TCP_HPP

// Host TCP transport for the remote bus. The stream / listener bodies
// (including client `connect`) are the shared BSD-socket variant
// (bsd/hal/tcp/bsd_tcp.hpp).
//
// Gated like the rest of the posix variant: active on POSIX host builds
// only (frameworks/_checker.hpp, M5HAL_FRAMEWORK_HAS_POSIX).

#if M5HAL_FRAMEWORK_HAS_POSIX

#include "../../../bsd/hal/tcp/bsd_tcp.hpp"

namespace m5::variants::frameworks::posix::hal::v2::tcp {

using namespace ::m5::hal::v2;

using TcpStream   = ::m5::hal::v2::detail::BsdTcpStream;
using TcpListener = ::m5::hal::v2::detail::BsdTcpListener;

}  // namespace m5::variants::frameworks::posix::hal::v2::tcp

#endif  // M5HAL_FRAMEWORK_HAS_POSIX

#endif
