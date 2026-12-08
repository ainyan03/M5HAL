// SPDX-License-Identifier: MIT
#ifndef M5_HAL_VARIANTS_FRAMEWORKS_ARDUINO_HAL_UART_UART_INL
#define M5_HAL_VARIANTS_FRAMEWORKS_ARDUINO_HAL_UART_UART_INL

#include "uart.hpp"

#if defined(ARDUINO)

#include "../../../../../hal/v2/diag.hpp"
#include "../../../../../hal/v2/resource_domain.hpp"

#include <cstdlib>
#include <cstdint>
#include <new>
#include <type_traits>
#include <utility>

namespace m5::hal::v2::uart {

namespace {
namespace impl_arduino {

constexpr uint16_t kNativeStreamProvider         = 0x0301;
constexpr uint16_t kNativeHardwareSerialProvider = 0x0302;

struct PendingNativeToken {
    bus::FixedNativeInterner<bus::NativeIdentity, bus::BusRegistry::kCapacity>* interner = nullptr;
    bus::NativeToken token{};

    ~PendingNativeToken()
    {
        if (interner != nullptr && token.valid()) {
            (void)interner->release(token);
        }
    }

    void dismiss()
    {
        interner = nullptr;
        token    = {};
    }
};

bus::BindingDescriptor makeNativeBinding(const IBusConfig& cfg, bus::NativeToken token, uint16_t provider)
{
    bus::BindingDescriptor binding;
    binding.provider    = provider;
    binding.ownership   = bus::Ownership::Borrowed;
    binding.native_kind = bus::NativeBindingKind::Native;
    binding.native      = token;
    binding.config_primary =
        static_cast<uint16_t>(cfg.pin_tx) | (static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_rx)) << 16u);
    binding.config_secondary =
        static_cast<uint16_t>(cfg.pin_rts) | (static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_cts)) << 16u);
    return binding;
}

bool borrowedSerialReady(::Stream& stream, bool hardware_serial)
{
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266)
    if (hardware_serial) {
        return static_cast<bool>(static_cast<::HardwareSerial&>(stream));
    }
#else
    (void)stream;
    (void)hardware_serial;
#endif
    return true;
}

template <class Port, class = void>
constexpr bool hasWriteCapacity = false;

template <class Port>
constexpr bool
    hasWriteCapacity<Port, std::void_t<decltype(static_cast<int>(std::declval<Port&>().availableForWrite()))>> = true;

template <class Port>
result_t<size_t> writeWithTimeout(Port& serial, const uint8_t* data, size_t len, uint32_t timeout_ms)
{
    auto& stream = static_cast<::Stream&>(serial);
    if constexpr (hasWriteCapacity<Port>) {
        const uint32_t started_ms = millis();
        do {
            const int available = serial.availableForWrite();
            if (available > 0) {
                const size_t written = stream.write(data, std::min(len, static_cast<size_t>(available)));
                if (written != 0) return written;
            }
            if (bus::remainingTimeout(started_ms, timeout_ms, millis()) == 0) break;
            delay(1);
        } while (bus::remainingTimeout(started_ms, timeout_ms, millis()) != 0);
    } else {
        // The core owns the wait when its stream cannot report TX buffer space.
        const size_t written = stream.write(data, len);
        if (written != 0) return written;
    }
    return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
}

}  // namespace impl_arduino
}  // namespace

result_t<void> Bus_arduino::teardown(void)
{
    auto locked = _state_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return m5::stl::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};

    if (_native_interner != nullptr && _native_token.valid()) {
        auto released = _native_interner->release(_native_token);
        if (!released.has_value()) {
            return released;
        }
    }
    _native_interner = nullptr;
    _native_token    = {};
    _serial          = nullptr;
    _hw_serial       = false;
    resetReadDrainState();
    return {};
}

bus::CloseOutcome Bus_arduino::closeBackend(void)
{
    auto closed = teardown();
    if (!closed.has_value()) {
        return bus::CloseOutcome::noMutation(closed.error());
    }
    return bus::CloseOutcome::success();
}

uint32_t Bus_arduino::reconfigSkips()
{
    return 0;  // All Arduino UART resources are configured by their owners.
}

result_t<void> Bus_arduino::adoptBorrowedNative(
    ::Stream& stream, bool hardware_serial, const IBusConfig& config,
    bus::FixedNativeInterner<bus::NativeIdentity, bus::BusRegistry::kCapacity>& interner, bus::NativeToken token)
{
    if (!token.valid()) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto initialized = initBorrowedDirect(config, stream, hardware_serial);
    if (!initialized.has_value()) {
        return initialized;
    }
    _native_interner = &interner;
    _native_token    = token;
    return {};
}

result_t<void> Bus_arduino::initBorrowedDirect(const IBusConfig& config, ::Stream& stream, bool hardware_serial)
{
    if (!initializationAllowed(false)) {
        return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (!impl_arduino::borrowedSerialReady(stream, hardware_serial)) {
        return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto reset = teardown();
    if (!reset.has_value()) {
        return reset;
    }
    auto locked = _state_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return m5::stl::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};
    _config          = config;
    _serial          = &stream;
    _hw_serial       = hardware_serial;
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        _serial = nullptr;
        return initialized;
    }
    return {};
}

result_t<void> Bus_arduino::init(const IBusConfig& config, native::Borrowed<::HardwareSerial> policy)
{
    return initBorrowedDirect(config, policy.resource(), true);
}

result_t<void> Bus_arduino::init(const IBusConfig& config, native::Borrowed<::Stream> policy)
{
    return initBorrowedDirect(config, policy.resource(), false);
}

result_t<std::shared_ptr<IBus>> Bus_arduino::acquireBorrowed(bus::IHalBackend& backend, const IBusConfig& cfg,
                                                             ::Stream& stream, bool hardware_serial, uint16_t provider)
{
    const auto* domain = backend.localResourceDomain();
    if (domain == nullptr) {
        return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    }

    if (!impl_arduino::borrowedSerialReady(stream, hardware_serial)) {
        return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    }
    const uint64_t address = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(&stream));
    auto identity          = bus::NativeIdentity::make(bus::NativeIdentityKind::ObjectAddress, {address});
    if (!identity.has_value()) {
        return m5::stl::make_unexpected(identity.error());
    }
    auto& interner = domain->nativeInterner();
    auto token     = interner.intern(identity.value());
    if (!token.has_value()) {
        return m5::stl::make_unexpected(token.error());
    }
    impl_arduino::PendingNativeToken pending{&interner, token.value()};
    auto key = bus::ResourceKey::makeToken(types::bus_kind_t::UART, bus::ResourceTag::Native, token.value(),
                                           static_cast<uint32_t>(bus::NativeIdentityKind::ObjectAddress));
    if (!key.has_value()) {
        return m5::stl::make_unexpected(key.error());
    }
    const auto binding = impl_arduino::makeNativeBinding(cfg, token.value(), provider);
    auto acquired      = backend.busRegistry().acquireOrFind(
        key.value(), binding,
        [&cfg](const std::shared_ptr<bus::IBus>& existing) -> result_t<void> {
            if (!BusTraits::configCompatible(static_cast<const IBusConfig&>(existing->getConfig()), cfg)) {
                return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        },
        [&]() -> result_t<std::shared_ptr<bus::IBus>> {
            std::unique_ptr<Bus_arduino> concrete{new (std::nothrow) Bus_arduino()};
            if (!concrete) {
                return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            concrete->bindLocalResources(backend.localResources());
            auto adopted = concrete->adoptBorrowedNative(stream, hardware_serial, cfg, interner, token.value());
            if (!adopted.has_value()) {
                return m5::stl::make_unexpected(adopted.error());
            }
            pending.dismiss();

            std::shared_ptr<Bus> facade{new (std::nothrow) Bus()};
            if (!facade) {
                return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            facade->bindLocalResources(backend.localResources());
            std::unique_ptr<IBus> selected{concrete.release()};
            auto installed = facade->adoptPortableBackend(std::move(selected), cfg);
            if (!installed.has_value()) {
                return m5::stl::make_unexpected(installed.error());
            }
            return std::shared_ptr<bus::IBus>{std::move(facade)};
        });
    if (!acquired.has_value()) {
        return m5::stl::make_unexpected(acquired.error());
    }
    return std::static_pointer_cast<IBus>(acquired.value());
}

result_t<std::shared_ptr<IBus>> NativeProvider_arduino<native::Borrowed<::HardwareSerial>>::acquire(
    bus::IHalBackend& backend, const IBusConfig& cfg, native::Borrowed<::HardwareSerial> policy)
{
    return Bus_arduino::acquireBorrowed(backend, cfg, policy.resource(), true,
                                        impl_arduino::kNativeHardwareSerialProvider);
}

result_t<std::shared_ptr<IBus>> NativeProvider_arduino<native::Borrowed<::Stream>>::acquire(
    bus::IHalBackend& backend, const IBusConfig& cfg, native::Borrowed<::Stream> policy)
{
    return Bus_arduino::acquireBorrowed(backend, cfg, policy.resource(), false, impl_arduino::kNativeStreamProvider);
}

result_t<void> Bus_arduino::beginOperationBackend(bus::OperationContext<uart::AccessConfig>&)
{
    // The lending code owns the line configuration. Read and write waits
    // are enforced by the HAL without changing the Stream timeout.
    if (_serial == nullptr) {
        return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    }
    return {};
}

result_t<void> Bus_arduino::endOperationBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    if (context.runtime.mode != bus::OperationMode::Tx) {
        context.runtime.ending = bus::EndState::NotRun;
        return {};
    }

    auto result = [&]() -> result_t<void> {
        if (context.runtime.mode == bus::OperationMode::Tx && _serial != nullptr) {
            _serial->flush();
        }
        return {};
    }();
    if (result.has_value()) {
        context.runtime.ending = bus::EndState::Released;
    } else {
        context.runtime.ending = bus::EndState::Unknown;
    }
    return result;
}

result_t<size_t> Bus_arduino::rawWrite(const uint8_t* data, size_t len, uint32_t timeout_ms)
{
    if (len == 0) return size_t{0};
    if (timeout_ms == types::TIMEOUT_FOREVER) return _serial->write(data, len);

    if constexpr (!impl_arduino::hasWriteCapacity<::Stream>) {
        // Some cores only expose the buffer query on the hardware UART type.
        if (_hw_serial) {
            return impl_arduino::writeWithTimeout(*static_cast<::HardwareSerial*>(_serial), data, len, timeout_ms);
        }
    }
    return impl_arduino::writeWithTimeout(*_serial, data, len, timeout_ms);
}

result_t<size_t> Bus_arduino::rawRead(uint8_t* buf, size_t len, uint32_t timeout_ms)
{
    const uint32_t start = millis();
    while (_serial->available() <= 0) {
        if (millis() - start >= timeout_ms) {
            return static_cast<size_t>(0);
        }
        delay(1);
    }
    size_t count = 0;
    while (count < len && _serial->available() > 0) {
        const int value = _serial->read();
        if (value < 0) {
            break;
        }
        buf[count++] = static_cast<uint8_t>(value);
    }
    return count;
}

result_t<size_t> Bus_arduino::rawReadableBytes()
{
    return static_cast<size_t>(_serial->available());
}

result_t<size_t> Bus_arduino::writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                           size_t len)
{
    auto result = Bus_streaming::writeBackend(context, src, len);
    return result;
}

result_t<size_t> Bus_arduino::readBackend(bus::OperationContext<uart::AccessConfig>& context, data::Sink* dst,
                                          size_t len)
{
    return Bus_streaming::readBackend(context, dst, len);
}

result_t<size_t> Bus_arduino::readableBytesBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    return Bus_streaming::readableBytesBackend(context);
}

}  // namespace m5::hal::v2::uart

#endif

#endif
