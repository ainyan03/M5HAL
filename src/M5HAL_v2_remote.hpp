// SPDX-License-Identifier: MIT
//
// Opt-in entry header for M5HAL v2 Remote Control (remote proxy buses,
// RemoteSession, remote::connect, Server, MuxFrameEncoder/Decoder, and
// BSD TCP server when available).
//
// Core local HAL users only need `#include <M5HAL_v2.hpp>` and do not pull in
// any of the headers below.
#ifndef M5_HAL_V2_REMOTE_HPP
#define M5_HAL_V2_REMOTE_HPP

#include "M5HAL_v2.hpp"

#include "./m5_hal/hal/v2/data/limited.hpp"
#include "./m5_hal/hal/v2/data/mux.hpp"
#include "./m5_hal/hal/v2/data/ring.hpp"
#include "./m5_hal/hal/v2/data/tap.hpp"
#include "./m5_hal/hal/v2/remote/remote.hpp"
#include "./m5_hal/hal/v2/remote/remote_connection.hpp"
#include "./m5_hal/hal/v2/remote/server.hpp"
#include "./m5_hal/hal/v2/remote/server_adapter.hpp"
#include "./m5_hal/variants/frameworks/remote/backend.hpp"
#include "./m5_hal/variants/frameworks/remote/session.hpp"
#if M5HAL_FRAMEWORK_HAS_BSD_SOCKET
#include "./m5_hal/variants/frameworks/bsd/hal/remote/tcp_server.hpp"
#endif

#endif  // M5_HAL_V2_REMOTE_HPP
