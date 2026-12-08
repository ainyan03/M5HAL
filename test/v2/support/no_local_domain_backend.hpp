// SPDX-License-Identifier: MIT
#ifndef M5HAL_TEST_SUPPORT_NO_LOCAL_DOMAIN_BACKEND_HPP
#define M5HAL_TEST_SUPPORT_NO_LOCAL_DOMAIN_BACKEND_HPP

#include <M5HAL_v2.hpp>

namespace m5hal_test_support {

// A backend with no local resource domain, which is how a remote backend
// looks to a native provider. Native policies must be refused on it with
// UNSUPPORTED before the backend is asked for anything: `calls` counts every
// request that reached it. Its owner domain id is 0, so a provider that
// skipped the check would fail differently (OUT_OF_RESOURCE).
struct NoLocalDomainBackend : m5::hal::v2::bus::IHalBackend {
    unsigned calls = 0;

    uint8_t ownerDomainId(void) const override
    {
        return 0;
    }
    m5::hal::v2::result_t<m5::hal::v2::bus::BusHandleToken> acquireBusPortable(
        m5::hal::v2::types::bus_kind_t, const m5::hal::v2::bus::ResourceKey&,
        const m5::hal::v2::bus::IBusConfig&) override
    {
        ++calls;
        return m5::stl::make_unexpected(m5::hal::v2::error::error_t::NOT_IMPLEMENTED);
    }
    m5::hal::v2::result_t<m5::hal::v2::bus::BusHandleToken> acquireBusLogical(
        m5::hal::v2::types::bus_kind_t, const m5::hal::v2::bus::ResourceKey&,
        const m5::hal::v2::bus::AllocationRequest&) override
    {
        ++calls;
        return m5::stl::make_unexpected(m5::hal::v2::error::error_t::NOT_IMPLEMENTED);
    }
    m5::hal::v2::result_t<void> commitBuses(m5::hal::v2::types::bus_kind_t, m5::hal::v2::bus::Wait) override
    {
        ++calls;
        return m5::stl::make_unexpected(m5::hal::v2::error::error_t::NOT_IMPLEMENTED);
    }
};

}  // namespace m5hal_test_support

#endif
