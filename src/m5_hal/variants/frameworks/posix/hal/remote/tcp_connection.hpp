// SPDX-License-Identifier: MIT
#ifndef M5_HAL_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_TCP_CONNECTION_HPP
#define M5_HAL_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_TCP_CONNECTION_HPP

#if M5HAL_FRAMEWORK_HAS_POSIX

#include "../../../bsd/hal/remote/tcp_connection.hpp"

#if M5HAL_DETAIL_BSD_TCP_AVAILABLE

#include "connection_core.hpp"

namespace m5::variants::frameworks::posix::hal::v2::remote {

using PosixTcpConnection = ::m5::hal::v2::remote::BsdTcpConnectionT<PosixRemoteConnectionCore>;

}  // namespace m5::variants::frameworks::posix::hal::v2::remote

#endif  // M5HAL_DETAIL_BSD_TCP_AVAILABLE

#endif  // M5HAL_FRAMEWORK_HAS_POSIX

#endif
