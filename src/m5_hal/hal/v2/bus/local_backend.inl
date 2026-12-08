// SPDX-License-Identifier: MIT
#ifndef M5_HAL_HAL_V2_BUS_LOCAL_BACKEND_INL_
#define M5_HAL_HAL_V2_BUS_LOCAL_BACKEND_INL_

#include "local_backend.hpp"

namespace m5::hal::v2::bus {

void LocalBackend::registerKind(ILocalKindAdapter& adapter)
{
    _slots[kindIndex(adapter.kind())].adapter = &adapter;
}

void LocalBackend::registerPortableProvider(ILocalPortableProvider& provider)
{
    _slots[kindIndex(provider.kind())].portable_provider = &provider;
}

void LocalBackend::adoptKind(std::unique_ptr<ILocalKindAdapter> adapter)
{
    if (!adapter) {
        return;
    }
    auto& slot = _slots[kindIndex(adapter->kind())];
    if (slot.adapter != nullptr) {
        return;  // borrowed registration wins; discard the offered object
    }
    if (auto lifetime = _lifetime.lock()) {
        adapter->bindLifetime(lifetime);
    }
    slot.owned_adapter = std::move(adapter);
    slot.adapter       = slot.owned_adapter.get();
}

void LocalBackend::adoptPortableProvider(std::unique_ptr<ILocalPortableProvider> provider)
{
    if (!provider) {
        return;
    }
    auto& slot = _slots[kindIndex(provider->kind())];
    if (slot.portable_provider != nullptr) {
        return;
    }
    slot.owned_provider    = std::move(provider);
    slot.portable_provider = slot.owned_provider.get();
}

result_t<void> LocalBackend::ensureKindRegistered(types::bus_kind_t kind, KindRegistrarFn registrar)
{
    if (registrar == nullptr) {
        return {};
    }
    auto& slot = _slots[kindIndex(kind)];
    if (slot.registration_attempted.load(std::memory_order_acquire)) {
        return {};
    }
    auto locked = _registration_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return m5::stl::make_unexpected(locked.error());
    }
    result_t<void> result{};
    if (!slot.registration_attempted.load(std::memory_order_relaxed)) {
        result = registrar(*this);
        if (result.has_value()) {
            // Latch only a successful run: a failed registrar (OOM) leaves
            // the slot unlatched so a later use can retry once memory is
            // available, instead of freezing the kind as NOT_IMPLEMENTED.
            slot.registration_attempted.store(true, std::memory_order_release);
        }
    }
    auto unlocked = _registration_mutex.unlock();
    if (result.has_value() && !unlocked.has_value()) {
        return m5::stl::make_unexpected(unlocked.error());
    }
    return result;
}

result_t<std::shared_ptr<IBus>> LocalBackend::acquireBusPortable(types::bus_kind_t kind, const ResourceKey& id,
                                                                 const IBusConfig& cfg)
{
    if (!id.isValid() || id.kind != kind || cfg.getBusKind() != kind) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto* provider = _slots[kindIndex(kind)].portable_provider;
    if (provider == nullptr) {
        return m5::stl::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    if (!(provider->identityFromConfig(cfg) == id)) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return busRegistry().acquireOrFind(
        id,
        [provider, &cfg](const std::shared_ptr<IBus>& existing) -> result_t<void> {
            if (!provider->configCompatible(existing->getConfig(), cfg)) {
                return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        },
        [this, provider, &cfg]() { return provider->createFacade(localResources(), cfg); });
}

result_t<std::shared_ptr<IBus>> LocalBackend::acquireBusLogical(types::bus_kind_t kind, const ResourceKey& id,
                                                                const AllocationRequest& req)
{
    if (!id.isValid() || id.kind != kind || req.kind != kind || !(req.identity == id) || req.config == nullptr ||
        !req.intent.valid()) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return m5::stl::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    auto acquired = busRegistry().acquireOrFind(
        id, [&](const std::shared_ptr<IBus>& existing) { return slot.adapter->checkLogicalReuse(*existing, req); },
        [&]() { return slot.adapter->createLogicalFacade(req); });
    if (!acquired.has_value()) {
        return acquired;
    }
    slot.adapter->retagIntent(*acquired.value(), req);
    return acquired;
}

result_t<void> LocalBackend::completeLogicalRequest(types::bus_kind_t kind, void* logical_config)
{
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return {};
    }
    return slot.adapter->completeLogical(logical_config);
}

result_t<void> LocalBackend::commitBuses(types::bus_kind_t kind, bus::Wait wait)
{
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return {};
    }
    auto* core = slot.adapter->allocationCore();
    if (!core) {
        return {};
    }
    return core->commitBuses(wait);
}

uint8_t LocalBackend::hardwareInUse(types::bus_kind_t kind) const
{
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return 0;
    }
    const auto* core = slot.adapter->allocationCore();
    return core != nullptr ? core->hardwareInUse() : 0;
}

result_t<int8_t> LocalBackend::claimController(types::bus_kind_t kind, const types::AllocationIntent& intent)
{
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return m5::stl::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    auto* core = slot.adapter->allocationCore();
    if (!core) {
        return m5::stl::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    return core->claimController(intent);
}

result_t<void> LocalBackend::releaseClaimedController(types::bus_kind_t kind, int8_t controller)
{
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return m5::stl::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    auto* core = slot.adapter->allocationCore();
    if (!core) {
        return m5::stl::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    return core->releaseClaimedController(controller);
}

size_t LocalBackend::kindIndex(types::bus_kind_t k)
{
    switch (k) {
        case types::bus_kind_t::I2C:
            return 0;
        case types::bus_kind_t::SPI:
            return 1;
        case types::bus_kind_t::UART:
            return 2;
        case types::bus_kind_t::I2S:
            return 3;
        case types::bus_kind_t::PDM:
            return 4;
        default:
            return 5;
    }
}

}  // namespace m5::hal::v2::bus

#endif  // M5_HAL_HAL_V2_BUS_LOCAL_BACKEND_INL_
