// SPDX-License-Identifier: MIT

#ifndef M5_HAL_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_CONNECTION_CORE_HPP
#define M5_HAL_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_CONNECTION_CORE_HPP

#include "../../../../../hal/v2/data/tap.hpp"
#include "../../../remote/connection_core.hpp"
#include "wire_dump.hpp"

#include <cstdint>
#include <memory>

#if M5HAL_FRAMEWORK_HAS_POSIX

namespace m5::variants::frameworks::posix::hal::v2::remote {

namespace m5hal = ::m5::hal::v2;

/*! @brief POSIX wrapper around RemoteConnectionCore adding WireDump/Tap
           decoration and 4096-byte host scratch buffers.
 */
class PosixRemoteConnectionCore final {
public:
    PosixRemoteConnectionCore(m5hal::remote::RemoteConnectionState& owner, m5hal::data::StreamReader& reader,
                              m5hal::data::StreamWriter& writer, const char* transport_name)
        : _dump_rx{_dump, transport_name, '<'},
          _dump_tx{_dump, transport_name, '>'},
          _tap_rx{reader, &_dump_rx},
          _tap_tx{writer, &_dump_tx},
          _core{owner,
                _tap_rx,
                _tap_tx,
                m5hal::data::DataSpan{_rx_scratch, sizeof(_rx_scratch)},
                m5hal::data::DataSpan{_tx_scratch, sizeof(_tx_scratch)},
                transport_name}
    {
    }

    ~PosixRemoteConnectionCore() = default;

    PosixRemoteConnectionCore(const PosixRemoteConnectionCore&)            = delete;
    PosixRemoteConnectionCore& operator=(const PosixRemoteConnectionCore&) = delete;

    m5hal::result_t<void> initialize(const m5hal::remote::DeviceConfig& cfg)
    {
        return _core.initialize(cfg);
    }

    void close()
    {
        _core.close();
    }

    m5hal::remote::RemoteSession& session()
    {
        return _core.session();
    }

    std::shared_ptr<m5hal::remote::RemoteSessionHandle> sessionHandle()
    {
        return _core.sessionHandle();
    }

    m5hal::remote::RemoteBackend& backend()
    {
        return _core.backend();
    }

    const m5hal::remote::Capabilities& capabilities() const
    {
        return _core.capabilities();
    }

    const m5hal::gpio::IGPIO* gpio() const
    {
        return _core.gpio();
    }

    std::unique_ptr<m5hal::remote::RemoteGpioOwner> releaseGpioOwnership()
    {
        return _core.releaseGpioOwnership();
    }

    m5hal::service::IService* service()
    {
        return _core.service();
    }

    void bindGpioEvents(m5hal::gpio::GPIOGroup& group, m5hal::types::gpio_slot_t slot)
    {
        _core.bindGpioEvents(group, slot);
    }

private:
    uint8_t _rx_scratch[4096];
    uint8_t _tx_scratch[4096];
    WireDump* _dump = WireDump::fromEnv();
    WireDumpWriter _dump_rx;
    WireDumpWriter _dump_tx;
    m5hal::data::TapReader _tap_rx;
    m5hal::data::TapWriter _tap_tx;
    m5hal::remote::RemoteConnectionCore _core;
};

}  // namespace m5::variants::frameworks::posix::hal::v2::remote

#endif  // M5HAL_FRAMEWORK_HAS_POSIX

#endif
