// SPDX-License-Identifier: MIT

#include "M5HAL_v2.hpp"

#include "m5_hal/hal/v2/frame/frame.inl"
#include "m5_hal/hal/v2/i2c/i2c.inl"
#include "m5_hal/hal/v2/i2c/slave.inl"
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

#if M5HAL_FRAMEWORK_HAS_ARDUINO
#include "./m5_hal/variants/frameworks/arduino/hal.inl"
#endif

#if M5HAL_FRAMEWORK_HAS_ESPIDF
#include "./m5_hal/variants/frameworks/espidf/hal.inl"
#endif

#if M5HAL_FRAMEWORK_HAS_POSIX
#include "./m5_hal/variants/frameworks/posix/hal.inl"
#endif

#include "./m5_hal/variants/frameworks/software/hal.inl"

namespace m5 {
namespace hal {
M5HAL_INLINE_V2 namespace v2
{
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
                bus::GlobalBusRegistry::instance(), backend.ownerDomainId(), &makeSoftwareBackendForI2C,
                &makeHardwareBackendForI2C, hardwareControllerCountForI2C(), topology,
                backend.resourceDomain().localResources()}
#else
            new (std::nothrow) bus::LocalKindAdapter<BusTraits>{
                bus::GlobalBusRegistry::instance(), backend.ownerDomainId(), &makeSoftwareBackendForI2C, nullptr, 0,
                topology, backend.resourceDomain().localResources()}
#endif
        };
        if (!adapter) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
#if M5HAL_V2_SELECTED_VARIANT_I2C != M5HAL_V2_VARIANT_ID_NONE
        std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
            new (std::nothrow)
                bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend, &selectedPortableNativeIdentity}};
        if (!portable) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
#endif
#if (M5HAL_V2_SELECTED_VARIANT_I2C == M5HAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF) && \
    (M5HAL_ESPIDF_I2C_SLAVE_LL || M5HAL_ESPIDF_I2C_SLAVE_LL_BE)
        struct OwnedEspidfI2cSlaveBus final : public SlaveBus_espidf {
            bus::LocalBackend* backend = nullptr;
            int8_t claimed_ctrl        = -1;
            std::shared_ptr<void> lifetime{};
            ~OwnedEspidfI2cSlaveBus() override
            {
                if (!registryBound()) {
                    (void)close();
                }
                if (backend != nullptr && claimed_ctrl >= 0 && accessLifecycleClosed()) {
                    (void)backend->releaseClaimedController(types::bus_kind_t::I2C, claimed_ctrl);
                }
            }
        };
        struct EspidfI2cSlaveProvider final : public bus::ILocalSlaveProvider {
            types::bus_kind_t kind(void) const override
            {
                return types::bus_kind_t::I2C;
            }
            result_t<bus::BusHandleToken> acquire(bus::LocalBackend& b, const bus::ResourceKey& id,
                                                  const bus::IBusConfig& raw_cfg) override
            {
                const uint8_t domain = b.ownerDomainId();
                if (domain == 0) {
                    return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
                }
                const auto& cfg = static_cast<const SlaveBusConfig&>(raw_cfg);
                if (cfg.controller < -1) {
                    return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
                }
                bus::BindingDescriptor binding{};
                bus::NativeClaim claim{};
                return bus::GlobalBusRegistry::instance().acquireOrFind(
                    domain, types::bus_kind_t::I2C, bus::BusRole::Slave, id, binding, claim,
                    [&](bus::IBus& existing) -> result_t<void> {
                        const auto& existing_cfg = static_cast<const SlaveBusConfig&>(existing.getConfig());
                        const bool same_stretch  = existing_cfg.tx_underrun.mode != TxUnderrun::Stretch ||
                                                  existing_cfg.tx_underrun.stretch_limit.microseconds() ==
                                                      cfg.tx_underrun.stretch_limit.microseconds();
                        const bool same_ctrl = cfg.controller == -1 || existing_cfg.controller == cfg.controller;
                        if (existing_cfg.pin_scl != cfg.pin_scl || existing_cfg.pin_sda != cfg.pin_sda ||
                            existing_cfg.address != cfg.address ||
                            existing_cfg.address_is_10bit != cfg.address_is_10bit ||
                            existing_cfg.tx_underrun.mode != cfg.tx_underrun.mode ||
                            existing_cfg.tx_underrun.fill_byte != cfg.tx_underrun.fill_byte || !same_stretch ||
                            !same_ctrl) {
                            return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
                        }
                        return {};
                    },
                    [&]() -> result_t<std::unique_ptr<bus::IBus>> {
                        SlaveBusConfig effective = cfg;
                        int8_t claimed_ctrl      = -1;
                        types::AllocationIntent intent{};
                        if (cfg.controller >= 0) {
                            intent.controller_id   = cfg.controller;
                            intent.controller_mode = types::ControllerMode::Require;
                        }
                        auto claimed = b.claimController(types::bus_kind_t::I2C, intent);
                        if (claimed.has_value()) {
                            claimed_ctrl         = claimed.value();
                            effective.controller = claimed_ctrl;
                        } else if (claimed.error() != error::error_t::NOT_IMPLEMENTED) {
                            return m5::stl::make_unexpected(claimed.error());
                        }
                        std::unique_ptr<OwnedEspidfI2cSlaveBus> bus{new (std::nothrow) OwnedEspidfI2cSlaveBus{}};
                        if (!bus) {
                            if (claimed_ctrl >= 0) {
                                (void)b.releaseClaimedController(types::bus_kind_t::I2C, claimed_ctrl);
                            }
                            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
                        }
                        bus->backend      = &b;
                        bus->claimed_ctrl = claimed_ctrl;
                        bus->lifetime     = b.localResources().lifetime;
                        bus->bindLocalResources(b.localResources());
                        auto initialized = bus->init(effective);
                        if (!initialized.has_value()) {
                            return m5::stl::make_unexpected(initialized.error());
                        }
                        return std::unique_ptr<bus::IBus>{std::move(bus)};
                    });
            }
        };
        std::unique_ptr<bus::ILocalSlaveProvider> slave_provider{new (std::nothrow) EspidfI2cSlaveProvider{}};
        if (!slave_provider) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
#endif
        backend.adoptKind(std::move(adapter));
#if M5HAL_V2_SELECTED_VARIANT_I2C != M5HAL_V2_VARIANT_ID_NONE
        backend.adoptPortableProvider(std::move(portable));
#endif
#if (M5HAL_V2_SELECTED_VARIANT_I2C == M5HAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF) && \
    (M5HAL_ESPIDF_I2C_SLAVE_LL || M5HAL_ESPIDF_I2C_SLAVE_LL_BE)
        backend.adoptSlaveProvider(std::move(slave_provider));
#endif
        return {};
    }

    result_t<SlaveBusHandle> BusView::acquireSlave(const SlaveBusConfig& cfg)
    {
        if (_backend == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        auto ensured = ensureLocalKind();
        if (!ensured.has_value()) {
            return m5::stl::make_unexpected(ensured.error());
        }
        const auto id = bus::ResourceKey::fromPins(types::bus_kind_t::I2C, {cfg.pin_scl, cfg.pin_sda});
        if (!id.isValid()) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        auto tok = _backend->acquireSlaveBus(types::bus_kind_t::I2C, id, cfg);
        if (!tok.has_value()) {
            return m5::stl::make_unexpected(tok.error());
        }
        return SlaveBusHandle{tok.value()};
    }

    result_t<void> BusView::close(SlaveBusHandle handle)
    {
        if (_backend == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        auto ensured = ensureLocalKind();
        if (!ensured.has_value()) {
            return m5::stl::make_unexpected(ensured.error());
        }
        return _backend->closeBus(types::bus_kind_t::I2C, handle.token());
    }

    result_t<bool> BusView::isBroken(SlaveBusHandle handle) const
    {
        if (_backend == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return bus::GlobalBusRegistry::instance().isBroken(handle.token(), types::bus_kind_t::I2C, bus::BusRole::Slave);
    }

    result_t<const char*> BusView::backendName(SlaveBusHandle handle) const
    {
        if (_backend == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return bus::GlobalBusRegistry::instance().backendName(handle.token(), types::bus_kind_t::I2C,
                                                              bus::BusRole::Slave);
    }

    result_t<types::backend_kind_t> BusView::backendKind(SlaveBusHandle handle) const
    {
        if (_backend == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return bus::GlobalBusRegistry::instance().backendKind(handle.token(), types::bus_kind_t::I2C,
                                                              bus::BusRole::Slave);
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
                bus::GlobalBusRegistry::instance(), backend.ownerDomainId(), &makeSoftwareBackendForSPI,
                &makeHardwareBackendForSPI, hardwareControllerCountForSPI(), topology,
                backend.resourceDomain().localResources()}
#else
            new (std::nothrow) bus::LocalKindAdapter<BusTraits>{
                bus::GlobalBusRegistry::instance(), backend.ownerDomainId(), &makeSoftwareBackendForSPI, nullptr, 0,
                topology, backend.resourceDomain().localResources()}
#endif
        };
        if (!adapter) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
#if M5HAL_V2_SELECTED_VARIANT_SPI != M5HAL_V2_VARIANT_ID_NONE
        std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
            new (std::nothrow)
                bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend, &selectedPortableNativeIdentity}};
        if (!portable) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
#endif
#if (M5HAL_V2_SELECTED_VARIANT_SPI == M5HAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF) && M5HAL_ESPIDF_SPI_HAS_SLAVE
        struct OwnedEspidfSpiSlaveBus final : public SpiSlaveBus_espidf {
            bus::LocalBackend* backend = nullptr;
            int8_t claimed_ctrl        = -1;
            std::shared_ptr<void> lifetime{};
            ~OwnedEspidfSpiSlaveBus() override
            {
                if (!registryBound()) {
                    (void)close();
                }
                if (backend != nullptr && claimed_ctrl >= 0 && accessLifecycleClosed()) {
                    (void)backend->releaseClaimedController(types::bus_kind_t::SPI, claimed_ctrl);
                }
            }
        };
        struct EspidfSpiSlaveProvider final : public bus::ILocalSlaveProvider {
            types::bus_kind_t kind(void) const override
            {
                return types::bus_kind_t::SPI;
            }
            result_t<bus::BusHandleToken> acquire(bus::LocalBackend& b, const bus::ResourceKey& id,
                                                  const bus::IBusConfig& raw_cfg) override
            {
                const uint8_t domain = b.ownerDomainId();
                if (domain == 0) {
                    return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
                }
                const auto& cfg = static_cast<const SlaveBusConfig&>(raw_cfg);
                if (cfg.controller < -1) {
                    return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
                }
                bus::BindingDescriptor binding{};
                bus::NativeClaim claim{};
                return bus::GlobalBusRegistry::instance().acquireOrFind(
                    domain, types::bus_kind_t::SPI, bus::BusRole::Slave, id, binding, claim,
                    [&](bus::IBus& existing) -> result_t<void> {
                        const auto& existing_cfg = static_cast<const SlaveBusConfig&>(existing.getConfig());
                        const bool same_ctrl     = cfg.controller == -1 || existing_cfg.controller == cfg.controller;
                        if (existing_cfg.pin_clk != cfg.pin_clk || existing_cfg.pin_mosi != cfg.pin_mosi ||
                            existing_cfg.pin_miso != cfg.pin_miso || existing_cfg.pin_cs != cfg.pin_cs ||
                            existing_cfg.spi_mode != cfg.spi_mode || existing_cfg.bit_order != cfg.bit_order ||
                            existing_cfg.tx_fill_byte != cfg.tx_fill_byte || !same_ctrl) {
                            return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
                        }
                        return {};
                    },
                    [&]() -> result_t<std::unique_ptr<bus::IBus>> {
                        SlaveBusConfig effective = cfg;
                        int8_t claimed_ctrl      = -1;
                        types::AllocationIntent intent{};
                        if (cfg.controller >= 0) {
                            intent.controller_id   = cfg.controller;
                            intent.controller_mode = types::ControllerMode::Require;
                        }
                        auto claimed = b.claimController(types::bus_kind_t::SPI, intent);
                        if (claimed.has_value()) {
                            claimed_ctrl         = claimed.value();
                            effective.controller = claimed_ctrl;
                        } else if (claimed.error() != error::error_t::NOT_IMPLEMENTED) {
                            return m5::stl::make_unexpected(claimed.error());
                        }
                        std::unique_ptr<OwnedEspidfSpiSlaveBus> bus{new (std::nothrow) OwnedEspidfSpiSlaveBus{}};
                        if (!bus) {
                            if (claimed_ctrl >= 0) {
                                (void)b.releaseClaimedController(types::bus_kind_t::SPI, claimed_ctrl);
                            }
                            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
                        }
                        bus->backend      = &b;
                        bus->claimed_ctrl = claimed_ctrl;
                        bus->lifetime     = b.localResources().lifetime;
                        bus->bindLocalResources(b.localResources());
                        auto initialized = bus->init(effective);
                        if (!initialized.has_value()) {
                            return m5::stl::make_unexpected(initialized.error());
                        }
                        return std::unique_ptr<bus::IBus>{std::move(bus)};
                    });
            }
        };
        std::unique_ptr<bus::ILocalSlaveProvider> slave_provider{new (std::nothrow) EspidfSpiSlaveProvider{}};
        if (!slave_provider) {
            return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
#endif
        backend.adoptKind(std::move(adapter));
#if M5HAL_V2_SELECTED_VARIANT_SPI != M5HAL_V2_VARIANT_ID_NONE
        backend.adoptPortableProvider(std::move(portable));
#endif
#if (M5HAL_V2_SELECTED_VARIANT_SPI == M5HAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF) && M5HAL_ESPIDF_SPI_HAS_SLAVE
        backend.adoptSlaveProvider(std::move(slave_provider));
#endif
        return {};
    }

    result_t<SlaveBusHandle> BusView::acquireSlave(const SlaveBusConfig& cfg)
    {
        if (_backend == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        auto ensured = ensureLocalKind();
        if (!ensured.has_value()) {
            return m5::stl::make_unexpected(ensured.error());
        }
        const auto id = bus::ResourceKey::fromPins(types::bus_kind_t::SPI, {cfg.pin_clk, cfg.pin_mosi, cfg.pin_miso});
        if (!id.isValid()) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        auto tok = _backend->acquireSlaveBus(types::bus_kind_t::SPI, id, cfg);
        if (!tok.has_value()) {
            return m5::stl::make_unexpected(tok.error());
        }
        return SlaveBusHandle{tok.value()};
    }

    result_t<void> BusView::close(SlaveBusHandle handle)
    {
        if (_backend == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        auto ensured = ensureLocalKind();
        if (!ensured.has_value()) {
            return m5::stl::make_unexpected(ensured.error());
        }
        return _backend->closeBus(types::bus_kind_t::SPI, handle.token());
    }

    result_t<bool> BusView::isBroken(SlaveBusHandle handle) const
    {
        if (_backend == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return bus::GlobalBusRegistry::instance().isBroken(handle.token(), types::bus_kind_t::SPI, bus::BusRole::Slave);
    }

    result_t<const char*> BusView::backendName(SlaveBusHandle handle) const
    {
        if (_backend == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return bus::GlobalBusRegistry::instance().backendName(handle.token(), types::bus_kind_t::SPI,
                                                              bus::BusRole::Slave);
    }

    result_t<types::backend_kind_t> BusView::backendKind(SlaveBusHandle handle) const
    {
        if (_backend == nullptr) {
            return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return bus::GlobalBusRegistry::instance().backendKind(handle.token(), types::bus_kind_t::SPI,
                                                              bus::BusRole::Slave);
    }
    }  // namespace spi

    namespace uart {
    result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
    {
#if M5HAL_V2_SELECTED_VARIANT_UART != M5HAL_V2_VARIANT_ID_NONE
        std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
            new (std::nothrow)
                bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend, &selectedPortableNativeIdentity}};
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
            new (std::nothrow)
                bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend, &selectedPortableNativeIdentity}};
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
            new (std::nothrow)
                bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend, &selectedPortableNativeIdentity}};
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
}
}  // namespace hal
}  // namespace m5
