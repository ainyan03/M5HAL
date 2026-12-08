// SPDX-License-Identifier: MIT

#include "M5HAL_v2_remote.hpp"

#include <cstring>
#include <limits>
#include "m5_hal/hal/v2/data/ring.inl"
#include "m5_hal/hal/v2/data/mux.inl"
#include "m5_hal/hal/v2/remote/bytecode_remote.inl"
#include "m5_hal/hal/v2/remote/server.inl"
#include "m5_hal/hal/v2/remote/server_bus_pool.inl"
#include "m5_hal/hal/v2/remote/server_adapter.inl"
#include "m5_hal/hal/v2/remote/server_handler.inl"
#include "m5_hal/hal/v2/remote/server_connection_wiring.inl"
#include "m5_hal/hal/v2/remote/remote_connection.inl"
#include "m5_hal/variants/frameworks/remote/session.inl"
#include "m5_hal/variants/frameworks/remote/stream_connection.hpp"
#include "m5_hal/variants/frameworks/remote/backend.inl"
#include "m5_hal/variants/frameworks/remote/remote_transfer.inl"
#if M5HAL_FRAMEWORK_HAS_POSIX && M5HAL_CONFIG_POSIX_UART
#include "m5_hal/variants/frameworks/posix/hal/remote/uart_connection.hpp"
#endif
#if M5HAL_FRAMEWORK_HAS_BSD_SOCKET
#include "m5_hal/variants/frameworks/bsd/hal/tcp/bsd_tcp.inl"
#include "m5_hal/variants/frameworks/bsd/hal/remote/tcp_connection.hpp"
#if M5HAL_FRAMEWORK_HAS_POSIX
#include "m5_hal/variants/frameworks/posix/hal/remote/tcp_connection.hpp"
#endif
#include "m5_hal/variants/frameworks/bsd/hal/remote/tcp_server.inl"
#endif
#include "m5_hal/variants/frameworks/remote/hal/i2c/i2c.inl"
#include "m5_hal/variants/frameworks/remote/hal/i2s/i2s.inl"
#include "m5_hal/variants/frameworks/remote/hal/pdm/pdm.inl"
#include "m5_hal/variants/frameworks/remote/hal/spi/spi.inl"
#include "m5_hal/variants/frameworks/remote/hal/uart/uart.inl"
#include "m5_hal/variants/frameworks/remote/hal/gpio/gpio.inl"

namespace m5 {
namespace hal {
M5HAL_INLINE_V2 namespace v2
{
    namespace remote {
    uint64_t nextRemoteSessionGeneration(void)
    {
        static runtime::Mutex mutex;
        static uint64_t next = 0;
        if (!mutex.lock(types::TIMEOUT_FOREVER)) {
            return 0;
        }
        const uint64_t result = next == std::numeric_limits<uint64_t>::max() ? 0 : ++next;
        (void)mutex.unlock();
        return result;
    }
    }  // namespace remote

    namespace {
    bool isLocalEndpoint(const char* endpoint)
    {
        return endpoint == nullptr || endpoint[0] == '\0' || ::strcmp(endpoint, "local") == 0;
    }
    }  // namespace

    // ---- Remote connect / session / capabilities / pump ----
    namespace remote {
    namespace {

    RemoteConnectionState* asRemoteConnection(Hal& hal)
    {
        auto* binding = hal.externalBinding();
        if (binding == nullptr || binding->bindingTypeTag() != kRemoteBindingTag) {
            return nullptr;
        }
        return static_cast<RemoteConnectionState*>(binding);
    }

    const RemoteConnectionState* asRemoteConnection(const Hal& hal)
    {
        const auto* binding = hal.externalBinding();
        if (binding == nullptr || binding->bindingTypeTag() != kRemoteBindingTag) {
            return nullptr;
        }
        return static_cast<const RemoteConnectionState*>(binding);
    }

    result_t<std::unique_ptr<bus::IHalBinding>> createUartBinding(const char* port, const DeviceConfig& cfg)
    {
#if M5HAL_FRAMEWORK_HAS_POSIX && M5HAL_CONFIG_POSIX_UART
        namespace posix_remote = ::m5::variants::frameworks::posix::hal::v2::remote;
        auto conn              = posix_remote::PosixUartConnection::create(port, cfg);
        if (!conn.has_value()) {
            return m5::stl::make_unexpected(conn.error());
        }
        return std::unique_ptr<bus::IHalBinding>{conn.value()};
#else
        (void)port;
        (void)cfg;
        return m5::stl::make_unexpected(error::error_t::NOT_IMPLEMENTED);
#endif
    }

    result_t<std::unique_ptr<bus::IHalBinding>> createTcpBinding(const char* endpoint, const DeviceConfig& cfg)
    {
#if M5HAL_FRAMEWORK_HAS_BSD_SOCKET && M5HAL_DETAIL_BSD_TCP_AVAILABLE
#if M5HAL_FRAMEWORK_HAS_POSIX
        namespace posix_remote = ::m5::variants::frameworks::posix::hal::v2::remote;
        auto conn              = posix_remote::PosixTcpConnection::create(endpoint, cfg);
#else
        auto conn = BsdTcpConnection::create(endpoint, cfg);
#endif
        if (!conn.has_value()) {
            return m5::stl::make_unexpected(conn.error());
        }
        return std::unique_ptr<bus::IHalBinding>{std::move(conn.value())};
#else
        (void)endpoint;
        (void)cfg;
        return m5::stl::make_unexpected(error::error_t::NOT_IMPLEMENTED);
#endif
    }

    }  // namespace

    bool hasRemoteConnection(const Hal& hal)
    {
        return asRemoteConnection(hal) != nullptr;
    }

    RemoteSession* session(Hal& hal)
    {
        auto* conn = asRemoteConnection(hal);
        return conn != nullptr ? &conn->session() : nullptr;
    }

    const Capabilities* capabilities(const Hal& hal)
    {
        const auto* conn = asRemoteConnection(hal);
        return conn != nullptr ? &conn->capabilities() : nullptr;
    }

    result_t<bool> pump(Hal& hal, const PumpConfig& cfg)
    {
        auto* conn = asRemoteConnection(hal);
        if (conn == nullptr || hal.backend() == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        auto keepalive = conn->keepalive(cfg);
        if (!keepalive.has_value()) {
            return m5::stl::make_unexpected(keepalive.error());
        }
        return hal.Services.runOnce();
    }

    result_t<void> connect(Hal& hal, const char* endpoint, const DeviceConfig& cfg)
    {
        if (isLocalEndpoint(endpoint)) {
            // Naming a device explicitly is a one-time decision: reject if already bound.
            return hal.beginLocalOnce();
        }
        if (::strncmp(endpoint, "uart:", 5) == 0) {
            return hal.bindExternal([&]() { return createUartBinding(endpoint + 5, cfg); });
        }
        if (::strncmp(endpoint, "tcp:", 4) == 0) {
            return hal.bindExternal([&]() { return createTcpBinding(endpoint + 4, cfg); });
        }
        return hal.bindExternal([]() -> result_t<std::unique_ptr<bus::IHalBinding>> {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        });
    }

    result_t<void> connect(Hal& hal, data::StreamReader& reader, data::StreamWriter& writer, const DeviceConfig& cfg)
    {
        return hal.bindExternal([&]() -> result_t<std::unique_ptr<bus::IHalBinding>> {
            auto conn = StreamRemoteConnection::create(reader, writer, cfg);
            if (!conn.has_value()) {
                return m5::stl::make_unexpected(conn.error());
            }
            return std::unique_ptr<bus::IHalBinding>{conn.value()};
        });
    }

    }  // namespace remote
}
}  // namespace hal
}  // namespace m5
