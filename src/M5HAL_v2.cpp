// SPDX-License-Identifier: MIT

#include "M5HAL_v2.hpp"

#include <limits>
#include "m5_hal/hal/v2/console.inl"
#include "m5_hal/hal/v2/log.inl"
#include "m5_hal/hal/v2/diag.inl"
#include "m5_hal/hal/v2/data/ring.inl"
#include "m5_hal/hal/v2/data/stream.inl"
#include "m5_hal/hal/v2/data/mux.inl"
#include "m5_hal/hal/v2/bus/bus.inl"
#include "m5_hal/hal/v2/bus/end_result.inl"
#include "m5_hal/hal/v2/bus/transfer_result.inl"
#include "m5_hal/hal/v2/bus/allocation_core.inl"
#include "m5_hal/hal/v2/bus/local_backend.inl"
#include "m5_hal/hal/v2/service/service.inl"
#include "m5_hal/hal/v2/gpio/group.inl"
#include "m5_hal/hal/v2/bytecode/bytecode.inl"
#include "m5_hal/hal/v2/frame/frame.inl"
#include "m5_hal/hal/v2/remote/server.inl"
#include "m5_hal/hal/v2/remote/server_bus_pool.inl"
#include "m5_hal/hal/v2/remote/server_adapter.inl"
#include "m5_hal/hal/v2/remote/server_handler.inl"
#include "m5_hal/hal/v2/remote/server_connection_wiring.inl"
#include "m5_hal/hal/v2/remote/remote_connection.inl"
#include "m5_hal/variants/frameworks/remote/session.inl"
#include "m5_hal/variants/frameworks/remote/backend.inl"
#include "m5_hal/variants/frameworks/remote/remote_transfer.inl"
#if M5HAL_FRAMEWORK_HAS_BSD_SOCKET
#include "m5_hal/variants/frameworks/bsd/hal/remote/tcp_server.inl"
#endif
#include "m5_hal/variants/frameworks/remote/hal/i2c/i2c.inl"
#include "m5_hal/variants/frameworks/remote/hal/i2s/i2s.inl"
#include "m5_hal/variants/frameworks/remote/hal/pdm/pdm.inl"
#include "m5_hal/variants/frameworks/remote/hal/spi/spi.inl"
#include "m5_hal/variants/frameworks/remote/hal/uart/uart.inl"
#include "m5_hal/variants/frameworks/remote/hal/gpio/gpio.inl"
#include "m5_hal/hal/v2/i2c/i2c.inl"
#include "m5_hal/hal/v2/i2c/slave.inl"
#include "m5_hal/hal/v2/memory/pool.inl"
#include "m5_hal/hal/v2/memory/allocator.inl"
#include "m5_hal/hal/v2/spi/spi.inl"
#include "m5_hal/hal/v2/uart/bus_streaming.inl"
#include "m5_hal/hal/v2/uart/bus_console.inl"
#include "m5_hal/hal/v2/uart/uart.inl"
#include "m5_hal/hal/v2/i2s/i2s.inl"
#include "m5_hal/hal/v2/pdm/pdm.inl"

#define M5HAL_STATIC_MACRO_PATH_IMPL M5HAL_STATIC_MACRO_CONCAT(M5HAL_V2_DETECTED_PLATFORM_VARIANT_PATH, hal.inl)

#if M5HAL_V2_DETECTED_PLATFORM_VARIANT_ID != M5HAL_V2_VARIANT_ID_NONE
#include M5HAL_STATIC_MACRO_PATH_IMPL
#endif

// Pull in the Arduino-backed implementation only when Arduino is available.
#if M5HAL_FRAMEWORK_HAS_ARDUINO
#include "./m5_hal/variants/frameworks/arduino/hal.inl"
#endif

// ESP-IDF framework variant impl hub. Arduino-on-IDF may compile this
// alongside the arduino framework variant; scan order controls defaults.
#if M5HAL_FRAMEWORK_HAS_ESPIDF
#include "./m5_hal/variants/frameworks/espidf/hal.inl"
#endif

// POSIX host framework variant impl hub (termios serial). Compiled only on a
// plain POSIX host build (see frameworks/_checker.hpp).
#if M5HAL_FRAMEWORK_HAS_POSIX
#include "./m5_hal/variants/frameworks/posix/hal.inl"
#endif

// software variant: always compiled in (provides bit-bang fallback)
#include "./m5_hal/variants/frameworks/software/hal.inl"

// ----- M5HALCore ctor + M5_Hal definition -----
//
// The includes above leave this TU in a "winner-binding complete"
// context, so `m5::hal::v2::gpio::getGPIO()` (the variant-supplied
// MCU GPIO `IGPIO*`) is resolvable here. Closing the
// `M5HALCore::ctor` body and the `M5_Hal` reference definition in
// this single spot keeps the file-stem exception confined to
// `m5_hal.hpp` (no separate `src/m5_hal/hal/v2/m5_hal.cpp`).
//
// An `addGPIO` failure inside the ctor is an invariant break — a
// correctly bound variant must succeed — so we assert /
// fail fast.

#include <algorithm>
#include <cassert>
#include <cstring>

#if defined(ESP_PLATFORM)
#include <esp_heap_caps.h>
#endif

#if defined(ESP_PLATFORM)
namespace {
uint32_t m5halEspidfHeapCaps(m5::hal::v2::memory::usage_t usage)
{
    using m5::hal::v2::memory::usage_t;
    switch (usage) {
        case usage_t::PersistentSlow:
            return MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;

        case usage_t::Persistent:
        default:
            return MALLOC_CAP_DEFAULT;
    }
}

void* m5halEspidfMalloc(size_t size, m5::hal::v2::memory::usage_t usage)
{
    if (usage == m5::hal::v2::memory::usage_t::Temp) {
        return m5::hal::v2::memory::detail::allocateEspidfTemp(size);
    }
    void* ptr = heap_caps_malloc(size, m5halEspidfHeapCaps(usage));
    if (ptr == nullptr && usage == m5::hal::v2::memory::usage_t::PersistentSlow) {
        ptr = heap_caps_malloc(size, MALLOC_CAP_DEFAULT);
    }
    return ptr;
}

void* m5halEspidfRealloc(void* ptr, size_t preserve_size, size_t new_size, m5::hal::v2::memory::usage_t usage)
{
    if (usage == m5::hal::v2::memory::usage_t::Temp) {
        // Keep the old allocation live if an aligned DMA buffer cannot be obtained.
        void* next = m5halEspidfMalloc(new_size, usage);
        if (next != nullptr) {
            std::memcpy(next, ptr, std::min(preserve_size, new_size));
            heap_caps_free(ptr);
        }
        return next;
    }
    void* next = heap_caps_realloc(ptr, new_size, m5halEspidfHeapCaps(usage));
    if (next == nullptr && usage == m5::hal::v2::memory::usage_t::PersistentSlow) {
        next = heap_caps_realloc(ptr, new_size, MALLOC_CAP_DEFAULT);
    }
    return next;
}

void m5halEspidfFree(void* ptr)
{
    heap_caps_free(ptr);
}
}  // namespace
#endif

// ---- remote connection header (needed by Hal::~Hal / session / capabilities) ----
#include "m5_hal/hal/v2/remote/remote_connection.hpp"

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

    namespace memory {
    Allocator& defaultAllocator()
    {
        return getM5_Hal().Memory;
    }
    }  // namespace memory

    namespace bus {
    const LocalResourceContext& defaultLocalResources(void)
    {
        static const LocalResourceContext resources = getM5_Hal().resourceDomain().localResources();
        return resources;
    }
    }  // namespace bus

    namespace detail {
    // Kind adapters/providers are NOT members here: each kind installs its
    // own on first use through the pull-registration hook
    // (`BusTraits::registerLocal` below, reached via
    // `IHalBackend::ensureKindRegistered` from that kind's BusView). A
    // consumer that never touches a kind therefore never links that kind's
    // backend graph, and never pays its construction cost either.
    struct LocalConnectionState {
        bus::LocalBackend backend;

        explicit LocalConnectionState(const ResourceDomain& domain) : backend{domain}
        {
        }

        void bindLifetime(const std::shared_ptr<LocalConnectionState>& self)
        {
            backend.bindLifetime(self);
        }
    };
    }  // namespace detail

    // ---- Pull registration: one registrar per kind ----
    //
    // Each registrar builds the same adapter/provider set the old eager
    // LocalConnectionState members did, but only when its kind is first used.
    // Construction failure returns OUT_OF_RESOURCE without publishing
    // anything, so the ensure latch stays unset and a later use retries.

    namespace i2c {
    result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
    {
        bus::LocalKindAdapter<BusTraits>::Topology topology{};
#if defined(M5HAL_DETAIL_I2C_HAS_HARDWARE_BACKEND_)
        topology = controllerTopologyForI2C();
#endif
        topology.complete_logical = [](LogicalBusConfig& config) -> result_t<void> {
#if defined(M5HAL_DETAIL_I2C_HAS_HARDWARE_BACKEND_) && M5HAL_ESPIDF_I2C_LP_POOL
            auto completed = completeLogicalForI2C(config);
            if (!completed.has_value()) {
                return completed;
            }
#endif
            // Validate after fixed-pin controllers have resolved omitted pins.
            if (config.pin_scl < 0 || config.pin_sda < 0) {
                return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            return {};
        };
        // The ctor resources must NOT carry the connection lifetime: the
        // adapter is owned by the backend, and a strong lifetime inside its
        // `_resources` would make the connection state own itself (the
        // adapter re-locks its weak lifetime binding on every use instead).
        std::unique_ptr<bus::LocalKindAdapter<BusTraits>> adapter{
#if defined(M5HAL_DETAIL_I2C_HAS_HARDWARE_BACKEND_)
            new (std::nothrow) bus::LocalKindAdapter<BusTraits>{
                backend.busRegistry(), &makeSoftwareBackendForI2C, &makeHardwareBackendForI2C,
                hardwareControllerCountForI2C(), topology, backend.resourceDomain().localResources()}
#else
            new (std::nothrow)
                bus::LocalKindAdapter<BusTraits>{backend.busRegistry(), &makeSoftwareBackendForI2C, nullptr, 0,
                                                 topology, backend.resourceDomain().localResources()}
#endif
        };
        if (!adapter) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
#if M5HAL_V2_SELECTED_VARIANT_I2C != M5HAL_V2_VARIANT_ID_NONE
        std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
            new (std::nothrow) bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend}};
        if (!portable) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        backend.adoptKind(std::move(adapter));
        backend.adoptPortableProvider(std::move(portable));
#else
        backend.adoptKind(std::move(adapter));
#endif
        return {};
    }
    }  // namespace i2c

    namespace spi {
    result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
    {
        bus::LocalKindAdapter<BusTraits>::Topology topology{};
        topology.complete_logical = [](LogicalBusConfig& config) -> result_t<void> {
            if (config.pin_clk < 0) {
                return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            return {};
        };
        std::unique_ptr<bus::LocalKindAdapter<BusTraits>> adapter{
#if defined(M5HAL_DETAIL_SPI_HAS_HARDWARE_BACKEND_)
            new (std::nothrow) bus::LocalKindAdapter<BusTraits>{
                backend.busRegistry(), &makeSoftwareBackendForSPI, &makeHardwareBackendForSPI,
                hardwareControllerCountForSPI(), topology, backend.resourceDomain().localResources()}
#else
            new (std::nothrow)
                bus::LocalKindAdapter<BusTraits>{backend.busRegistry(), &makeSoftwareBackendForSPI, nullptr, 0,
                                                 topology, backend.resourceDomain().localResources()}
#endif
        };
        if (!adapter) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
#if M5HAL_V2_SELECTED_VARIANT_SPI != M5HAL_V2_VARIANT_ID_NONE
        std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
            new (std::nothrow) bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend}};
        if (!portable) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        backend.adoptKind(std::move(adapter));
        backend.adoptPortableProvider(std::move(portable));
#else
        backend.adoptKind(std::move(adapter));
#endif
        return {};
    }
    }  // namespace spi

    namespace uart {
    result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
    {
#if M5HAL_V2_SELECTED_VARIANT_UART != M5HAL_V2_VARIANT_ID_NONE
        std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
            new (std::nothrow) bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend}};
        if (!portable) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        backend.adoptPortableProvider(std::move(portable));
#else
        (void)backend;
#endif
        return {};
    }
    }  // namespace uart

    namespace i2s {
    result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
    {
#if M5HAL_V2_SELECTED_VARIANT_I2S != M5HAL_V2_VARIANT_ID_NONE
        std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
            new (std::nothrow) bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend}};
        if (!portable) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        backend.adoptPortableProvider(std::move(portable));
#else
        (void)backend;
#endif
        return {};
    }
    }  // namespace i2s

    namespace pdm {
    result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
    {
#if M5HAL_V2_SELECTED_VARIANT_PDM != M5HAL_V2_VARIANT_ID_NONE
        std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
            new (std::nothrow) bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend}};
        if (!portable) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        backend.adoptPortableProvider(std::move(portable));
#else
        (void)backend;
#endif
        return {};
    }
    }  // namespace pdm

    namespace {

    bool isLocalEndpoint(const char* endpoint)
    {
        return endpoint == nullptr || endpoint[0] == '\0' || ::strcmp(endpoint, "local") == 0;
    }
    }  // namespace

    // ---- Hal dtor + session/capabilities accessors (always defined) ----

    Hal::~Hal()
    {
        setBackendAll(nullptr);
        if (_connection != nullptr && _connection->service() != nullptr) {
            // Destruction cannot report teardown status. Normal connection
            // replacement propagates the exact remove() result before it
            // releases the service owner.
            (void)Services.remove(*_connection->service());
        }
        if (_has_remote_gpio) {
            (void)Gpio.removeGPIO(_remote_gpio_slot);
            _has_remote_gpio = false;
        }
        delete _connection;
        _connection = nullptr;
        _local_connection.reset();
        // Avoid recursive destruction through RemoteGpioOwner::next after a
        // long-running process has reconnected many times.
        while (_retired_remote_gpios != nullptr) {
            auto next             = std::move(_retired_remote_gpios->next);
            _retired_remote_gpios = std::move(next);
        }
    }

    remote::RemoteSession* Hal::session(void)
    {
        return _connection != nullptr ? &_connection->session() : nullptr;
    }

    const remote::Capabilities* Hal::capabilities(void) const
    {
        return _connection != nullptr ? &_connection->capabilities() : nullptr;
    }

    result_t<bool> Hal::pumpRemote(const remote::PumpConfig& cfg)
    {
        if (_connection == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        auto keepalive = _connection->keepalive(cfg);
        if (!keepalive.has_value()) {
            return m5::stl::make_unexpected(keepalive.error());
        }
        return Services.runOnce();
    }

    result_t<void> Hal::connect(const char* endpoint, const remote::DeviceConfig& cfg)
    {
        if (isLocalEndpoint(endpoint)) {
            auto ensure_local_gpio = [&]() -> result_t<void> {
                if (Gpio.hasGPIO(0)) {
                    return {};
                }
                auto added = Gpio.addGPIO(gpio::getGPIO(), 0);
                if (!added.has_value()) {
                    return m5::stl::make_unexpected(added.error());
                }
                return {};
            };
            if (!_local_connection) {
                auto& state = *_domain._state;
                auto locked = state.local_connection_mutex.lock(types::TIMEOUT_FOREVER);
                if (!locked.has_value()) {
                    return m5::stl::make_unexpected(locked.error());
                }
                auto shared = std::static_pointer_cast<detail::LocalConnectionState>(state.local_connection.lock());
                if (!shared) {
                    shared = std::shared_ptr<detail::LocalConnectionState>{new (std::nothrow)
                                                                               detail::LocalConnectionState(_domain)};
                    if (shared) {
                        shared->bindLifetime(shared);
                        state.local_connection = shared;
                    }
                }
                auto unlocked = state.local_connection_mutex.unlock();
                if (!unlocked.has_value()) {
                    return m5::stl::make_unexpected(unlocked.error());
                }
                if (!shared) {
                    return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
                }
                _local_connection = std::move(shared);
            }
            auto* local = &_local_connection->backend;
            if (_connection == nullptr && _backend == local) {
                return ensure_local_gpio();
            }

            const bool restore_remote_gpio = _has_remote_gpio;
            const auto remote_gpio_slot    = _remote_gpio_slot;
            const bool had_local_gpio      = Gpio.hasGPIO(0);
            const auto* remote_gpio = restore_remote_gpio && _connection != nullptr ? _connection->gpio() : nullptr;
            if (_has_remote_gpio) {
                (void)Gpio.removeGPIO(_remote_gpio_slot);
                _has_remote_gpio = false;
            }
            auto local_gpio = ensure_local_gpio();
            if (!local_gpio.has_value()) {
                if (restore_remote_gpio) {
                    auto restored = Gpio.addGPIO(remote_gpio, remote_gpio_slot);
                    if (restored.has_value()) {
                        _remote_gpio_slot = remote_gpio_slot;
                        _has_remote_gpio  = true;
                    }
                }
                return m5::stl::make_unexpected(local_gpio.error());
            }
            if (_connection != nullptr && _connection->service() != nullptr) {
                auto removed = Services.remove(*_connection->service());
                if (!removed.has_value()) {
                    if (!had_local_gpio) {
                        auto removed_local = Gpio.removeGPIO(0);
                        if (!removed_local.has_value()) {
                            return m5::stl::make_unexpected(removed_local.error());
                        }
                    }
                    if (restore_remote_gpio) {
                        auto restored = Gpio.addGPIO(remote_gpio, remote_gpio_slot);
                        if (!restored.has_value()) {
                            return m5::stl::make_unexpected(restored.error());
                        }
                        _remote_gpio_slot = remote_gpio_slot;
                        _has_remote_gpio  = true;
                    }
                    return m5::stl::make_unexpected(removed.error());
                }
            }
            auto* old_connection = _connection;
            if (old_connection != nullptr) {
                auto old_handle = old_connection->sessionHandle();
                if (old_handle) {
                    (void)old_handle->close();
                }
                retireRemoteGPIO();
            }
            _connection = nullptr;
            setBackendAll(local);
            delete old_connection;
            return {};
        }

        if (::strncmp(endpoint, "uart:", 5) == 0) {
            return initUart(endpoint + 5, cfg);
        }
        if (::strncmp(endpoint, "tcp:", 4) == 0) {
            return initTcp(endpoint + 4, cfg);
        }
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    result_t<void> Hal::init(void)
    {
        if (_backend != nullptr) {
            return {};
        }
        return connect(nullptr);
    }

    // ---- initUart / initTcp fallback (when no platform provides them) ----
#if !defined(M5HAL_DETAIL_REMOTE_UART_DEFINED_)
    result_t<void> Hal::initUart(const char*, const remote::DeviceConfig&)
    {
        return m5::stl::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
#endif
#if !defined(M5HAL_DETAIL_REMOTE_TCP_DEFINED_)
    result_t<void> Hal::initTcp(const char*, const remote::DeviceConfig&)
    {
        return m5::stl::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
#endif

    M5HALCore::M5HALCore()
#if defined(ESP_PLATFORM)
        : _hal{ResourceDomain{memory::FallbackOps{&m5halEspidfMalloc, &m5halEspidfRealloc, &m5halEspidfFree}}}
#endif
    {
        auto initialized = _hal.init();
        assert(initialized.has_value() && "M5HALCore::ctor: default local domain initialization failed");
        (void)initialized;
    }

    Hal& M5_Hal = getM5_Hal();
}
}  // namespace hal
}  // namespace m5
