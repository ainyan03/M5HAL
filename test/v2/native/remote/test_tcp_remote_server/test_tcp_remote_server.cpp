// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <M5HAL_v2.hpp>
#include <m5_hal/hal/v2/remote/server_handler.hpp>
#include <m5_hal/variants/frameworks/posix/hal/remote/tcp_connection.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

namespace {

using namespace m5::hal::v2;
namespace posix_remote = m5::variants::frameworks::posix::hal::v2::remote;

// Endpoint parsing rejects out-of-range ports before any socket work.
// Regression anchor: the port accumulator only checked 65535 after the
// digit loop, so a long digit string could wrap unsigned long back into
// range and "connect" to an unintended port.
TEST(PosixTcpEndpointParse, RejectsOutOfRangeAndOverflowingPorts)
{
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 50;

    const char* bad_endpoints[] = {
        "127.0.0.1:0", "127.0.0.1:65536",
        "127.0.0.1:4294967297",            // wraps 32-bit unsigned long to 1
        "127.0.0.1:18446744073709551617",  // wraps 64-bit unsigned long to 1
    };
    for (const char* ep : bad_endpoints) {
        auto r = posix_remote::PosixTcpConnection::create(ep, cfg);
        ASSERT_FALSE(r.has_value()) << ep;
        EXPECT_EQ(r.error(), error::error_t::INVALID_ARGUMENT) << ep;
    }
}

#define ASSERT_OK_RESULT(expr)                                                           \
    do {                                                                                 \
        auto m5hal_result = (expr);                                                      \
        ASSERT_TRUE(m5hal_test_support::resultCompleted(m5hal_result))                   \
            << "err=" << error::toString(m5hal_test_support::resultError(m5hal_result)); \
    } while (false)

#define EXPECT_OK_RESULT(expr)                                                           \
    do {                                                                                 \
        auto m5hal_result = (expr);                                                      \
        EXPECT_TRUE(m5hal_test_support::resultCompleted(m5hal_result))                   \
            << "err=" << error::toString(m5hal_test_support::resultError(m5hal_result)); \
    } while (false)

class RemoteTestHal : public Hal {
public:
    explicit RemoteTestHal(bus::IHalBackend* backend) : Hal{backend}
    {
    }
};

// The transport seam counts requests rather than emulating a peer. These
// assertions are about requests that must stop before they reach the wire.
class StaticIntentTransportSpy : public bus::IHalBackend {
public:
    bus::BusRegistry& busRegistry() override
    {
        return _registry;
    }
    const bus::BusRegistry& busRegistry() const override
    {
        return _registry;
    }
    result_t<void> commitBuses(types::bus_kind_t, bus::Wait) override
    {
        return {};
    }
    result_t<std::shared_ptr<bus::IBus>> acquireBusLogical(types::bus_kind_t, const bus::ResourceKey&,
                                                           const bus::AllocationRequest&) override
    {
        ++requests;
        return m5::stl::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    unsigned requests = 0;

private:
    bus::BusRegistry _registry;
};

TEST(RemoteLogicalAcquire, StaticKindsRejectUnsupportedIntentsBeforeTransport)
{
    StaticIntentTransportSpy backend;
    RemoteTestHal hal{&backend};
    auto expectRejected = [](auto& view, auto cfg) {
        cfg.intent.forbid = types::backend_caps::HARDWARE;
        auto unsupported  = view.acquire(cfg);
        ASSERT_FALSE(unsupported.has_value());
        EXPECT_EQ(unsupported.error(), error::error_t::UNSUPPORTED);
        cfg.intent.require = types::backend_caps::HARDWARE;
        auto invalid       = view.acquire(cfg);
        ASSERT_FALSE(invalid.has_value());
        EXPECT_EQ(invalid.error(), error::error_t::INVALID_ARGUMENT);
    };
    expectRejected(hal.UART, uart::LogicalBusConfig{});
    expectRejected(hal.I2S, i2s::LogicalBusConfig{});
    expectRejected(hal.PDM, pdm::LogicalBusConfig{});
    EXPECT_EQ(backend.requests, 0u);

    auto valid = hal.UART.acquire(uart::LogicalBusConfig{});
    ASSERT_FALSE(valid.has_value());
    EXPECT_EQ(valid.error(), error::error_t::NOT_CONNECTED);
    EXPECT_EQ(backend.requests, 1u);
}

struct ConnectOutcome {
    std::unique_ptr<posix_remote::PosixTcpConnection> conn;
    error::error_t err = error::error_t::UNKNOWN_ERROR;
};

void peerPollServer(void* ctx)
{
    auto* server = static_cast<remote::BsdTcpRemoteServer*>(ctx);
    (void)server->service();
}

ConnectOutcome connectClient(remote::BsdTcpRemoteServer& server)
{
    char endpoint[64];
    std::snprintf(endpoint, sizeof(endpoint), "127.0.0.1:%u", static_cast<unsigned>(server.boundPort()));

    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 200;

    std::atomic<bool> done{false};
    posix_remote::PosixTcpConnection* raw = nullptr;
    error::error_t err                    = error::error_t::UNKNOWN_ERROR;

    std::thread worker([&]() {
        auto r = posix_remote::PosixTcpConnection::create(endpoint, cfg);
        if (r.has_value()) {
            raw = r.value();
            err = error::error_t::OK;
        } else {
            err = r.error();
        }
        done.store(true, std::memory_order_release);
    });

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!done.load(std::memory_order_acquire) && std::chrono::steady_clock::now() < deadline) {
        auto serviced = server.service();
        if (!serviced.has_value()) {
            err = serviced.error();
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    worker.join();

    ConnectOutcome out;
    out.err = err;
    if (raw != nullptr) {
        out.conn.reset(raw);
        out.conn->session().setPeerPoll(&peerPollServer, &server);
    }
    return out;
}

size_t usedI2CSlots(const remote::ServerPhysicalBusPool& phys)
{
    size_t count = 0;
    for (size_t i = 0; i < remote::kServerBusPoolSlots; ++i) {
        if (phys.i2c[i].used) {
            ++count;
        }
    }
    return count;
}

const remote::PhysI2CSlot* firstUsedI2CSlot(const remote::ServerPhysicalBusPool& phys)
{
    for (size_t i = 0; i < remote::kServerBusPoolSlots; ++i) {
        if (phys.i2c[i].used) {
            return &phys.i2c[i];
        }
    }
    return nullptr;
}

const remote::PhysI2CSlot* findI2CSlotByRefcount(const remote::ServerPhysicalBusPool& phys, uint8_t refcount)
{
    for (size_t i = 0; i < remote::kServerBusPoolSlots; ++i) {
        if (phys.i2c[i].used && phys.i2c[i].refcount == refcount) {
            return &phys.i2c[i];
        }
    }
    return nullptr;
}

bool serviceUntil(remote::BsdTcpRemoteServer& server, size_t want_count)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        auto r = server.service();
        if (!r.has_value()) {
            return false;
        }
        if (r.value() == want_count) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

bool waitForConnectionCount(remote::BsdTcpRemoteServer& server, size_t want_count)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        if (server.connectionCount() == want_count) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

struct SessionPair {
    memory::Allocator& alloc = memory::defaultAllocator();
    uint8_t wire_ab_buf[4096], wire_ba_buf[4096];
    data::RingFIFO wire_ab, wire_ba;
    data::MuxFrameEncoder enc_a{alloc}, enc_b{alloc};
    data::MuxFrameDecoder dec_a{alloc}, dec_b{alloc};

    SessionPair()
    {
        wire_ab.setBuf(wire_ab_buf, sizeof(wire_ab_buf));
        wire_ba.setBuf(wire_ba_buf, sizeof(wire_ba_buf));
    }
};

class RecordingUARTBus : public uart::IBus {
public:
    result_t<void> endOperationBackend(bus::OperationContext<uart::AccessConfig>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }

    explicit RecordingUARTBus(size_t max_write) : max_write_per_call{max_write}
    {
    }

    result_t<size_t> writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                  size_t len) override
    {
        last_cfg = context.config;
        ++write_calls;
        const size_t limit = len < max_write_per_call ? len : max_write_per_call;
        size_t done        = 0;
        while (done < limit && src != nullptr && !src->eof()) {
            auto p = src->peek(limit - done);
            if (!p.has_value()) {
                return m5::stl::make_unexpected(p.error());
            }
            if (p.value().size == 0) {
                break;
            }
            bytes.insert(bytes.end(), p.value().data, p.value().data + p.value().size);
            auto adv = src->advance(p.value().size);
            if (!adv.has_value()) {
                return m5::stl::make_unexpected(adv.error());
            }
            done += p.value().size;
        }
        return done;
    }

    size_t max_write_per_call = 0;
    size_t write_calls        = 0;
    uart::AccessConfig last_cfg{};
    std::vector<uint8_t> bytes;
};

class TcpRemoteServerE2E : public ::testing::Test {
protected:
    void SetUp() override
    {
        ASSERT_OK_RESULT(M5_Hal.init());
        ASSERT_OK_RESULT(server.begin(0, "127.0.0.1"));
        ASSERT_NE(server.boundPort(), 0u);
    }

    void TearDown() override
    {
        server.end();
    }

    ConnectOutcome connectOk()
    {
        auto out = connectClient(server);
        EXPECT_EQ(out.err, error::error_t::OK) << "err=" << error::toString(out.err);
        EXPECT_NE(out.conn, nullptr);
        return out;
    }

    remote::BsdTcpRemoteServer server;
};

class ServerPump {
public:
    explicit ServerPump(remote::BsdTcpRemoteServer& server) : _server{server}, _worker{[this]() { run(); }}
    {
    }

    ~ServerPump()
    {
        _running.store(false, std::memory_order_release);
        _worker.join();
    }

private:
    void run()
    {
        while (_running.load(std::memory_order_acquire)) {
            (void)_server.service();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    remote::BsdTcpRemoteServer& _server;
    std::atomic<bool> _running{true};
    std::thread _worker;
};

TEST_F(TcpRemoteServerE2E, TwoClientsConnectAndReceiveCapabilities)
{
    auto a = connectOk();
    auto b = connectOk();

    ASSERT_NE(a.conn, nullptr);
    ASSERT_NE(b.conn, nullptr);
    EXPECT_EQ(a.conn->capabilities().proto_ver, remote::kProtocolVersion);
    EXPECT_EQ(b.conn->capabilities().proto_ver, remote::kProtocolVersion);
    EXPECT_TRUE(a.conn->capabilities().supports_bus_create);
    EXPECT_TRUE(b.conn->capabilities().supports_bus_create);
    EXPECT_EQ(server.connectionCount(), 2u);
}

TEST_F(TcpRemoteServerE2E, I2CBusCreatesSharePhysicalSlotsAcrossClients)
{
    auto a = connectOk();
    auto b = connectOk();
    ASSERT_NE(a.conn, nullptr);
    ASSERT_NE(b.conn, nullptr);

    RemoteTestHal hal_a{&a.conn->backend()};
    RemoteTestHal hal_b{&b.conn->backend()};

    auto a_bus = hal_a.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(a_bus.has_value()) << "err=" << error::toString(a_bus.error());
    auto b_bus = hal_b.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(b_bus.has_value()) << "err=" << error::toString(b_bus.error());

    EXPECT_EQ(usedI2CSlots(server.physicalPool()), 1u);
    ASSERT_NE(firstUsedI2CSlot(server.physicalPool()), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(server.physicalPool())->refcount, 2u);

    auto b_other = hal_b.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(19).setPinSda(18));
    ASSERT_TRUE(b_other.has_value()) << "err=" << error::toString(b_other.error());
    EXPECT_EQ(usedI2CSlots(server.physicalPool()), 2u);
    EXPECT_NE(findI2CSlotByRefcount(server.physicalPool(), 2), nullptr);
    EXPECT_NE(findI2CSlotByRefcount(server.physicalPool(), 1), nullptr);
}

TEST_F(TcpRemoteServerE2E, TransportDisconnectReleasesLeasesAndKeepsOtherClientAlive)
{
    auto a = connectOk();
    auto b = connectOk();
    ASSERT_NE(a.conn, nullptr);
    ASSERT_NE(b.conn, nullptr);

    RemoteTestHal hal_a{&a.conn->backend()};
    RemoteTestHal hal_b{&b.conn->backend()};
    auto a_bus = hal_a.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(a_bus.has_value()) << "err=" << error::toString(a_bus.error());
    auto b_bus = hal_b.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(b_bus.has_value()) << "err=" << error::toString(b_bus.error());
    ASSERT_EQ(firstUsedI2CSlot(server.physicalPool())->refcount, 2u);

    // A transport close must drop only that connection's bus_id leases —
    // the surviving client keeps its shared physical bus.
    a.conn.reset();
    ASSERT_TRUE(serviceUntil(server, 1));
    ASSERT_NE(firstUsedI2CSlot(server.physicalPool()), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(server.physicalPool())->refcount, 1u);

    EXPECT_OK_RESULT(b.conn->session().ping());
    EXPECT_EQ(server.connectionCount(), 1u);
}

TEST_F(TcpRemoteServerE2E, ThirdClientIsRejectedWhenSlotsAreFull)
{
    auto a = connectOk();
    auto b = connectOk();
    ASSERT_NE(a.conn, nullptr);
    ASSERT_NE(b.conn, nullptr);
    ASSERT_EQ(server.connectionCount(), remote::BsdTcpRemoteServer::kMaxConnections);

    auto c = connectClient(server);
    EXPECT_EQ(c.conn, nullptr);
    EXPECT_NE(c.err, error::error_t::OK) << "err=" << error::toString(c.err);
    EXPECT_EQ(server.connectionCount(), remote::BsdTcpRemoteServer::kMaxConnections);
}

TEST_F(TcpRemoteServerE2E, ConnectionExposesRemoteGpioAfterSubscribeRoundTrip)
{
    // GPIO_remote construction on the client side only survives if HelloResp
    // reports has_gpio=true AND the follow-up GpioSubscribe round trip
    // succeeds (constructGPIO() deletes and nulls the object on either
    // failure). Both require the server's ConnectionWiring to hand the
    // handler a non-null gpio/gpio_group and to register
    // setGpioSubscribeHandler on the runner, so this single check exercises
    // that whole per-connection wiring path over the wire.
    server.setConnectionSetupHandler(
        [](void*, remote::Server& srv) -> result_t<void> {
            srv.setGPIOGroup(M5_Hal.Gpio);
            return {};
        },
        nullptr);

    auto a = connectOk();
    ASSERT_NE(a.conn, nullptr);

    EXPECT_TRUE(a.conn->capabilities().has_gpio);
    EXPECT_GT(a.conn->capabilities().gpio_port_count, 0);
    ASSERT_NE(a.conn->gpio(), nullptr);
    EXPECT_EQ(a.conn->gpio()->getPortCount(), 1);
}

TEST_F(TcpRemoteServerE2E, HalRemoteGpioUsesLowestFreeSlotBeyondOne)
{
    server.setConnectionSetupHandler(
        [](void*, remote::Server& srv) -> result_t<void> {
            srv.setGPIOGroup(M5_Hal.Gpio);
            return {};
        },
        nullptr);

    const gpio::IGPIO* filler = M5_Hal.Gpio.getGPIO(0);
    ASSERT_NE(filler, nullptr);

    Hal hal;
    ASSERT_OK_RESULT(hal.Gpio.addGPIO(filler, 0));
    ASSERT_OK_RESULT(hal.Gpio.addGPIO(filler, 1));

    char remote_endpoint[96];
    std::snprintf(remote_endpoint, sizeof(remote_endpoint), "tcp:127.0.0.1:%u",
                  static_cast<unsigned>(server.boundPort()));

    ServerPump pump{server};
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 500;
    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    ASSERT_TRUE(hal.hasRemoteGpio());
    EXPECT_EQ(hal.remoteGpioSlot(), 2);
    ASSERT_NE(hal.Gpio.getGPIO(2), nullptr);
    EXPECT_NE(hal.Gpio.getGPIO(2), filler);
}

TEST_F(TcpRemoteServerE2E, HalRemoteGpioFullGroupFailurePreservesRemoteBinding)
{
    std::atomic<bool> expose_gpio{false};
    server.setConnectionSetupHandler(
        [](void* ctx, remote::Server& srv) -> result_t<void> {
            if (static_cast<std::atomic<bool>*>(ctx)->load(std::memory_order_acquire)) {
                srv.setGPIOGroup(M5_Hal.Gpio);
            }
            return {};
        },
        &expose_gpio);

    char remote_endpoint[96];
    std::snprintf(remote_endpoint, sizeof(remote_endpoint), "tcp:127.0.0.1:%u",
                  static_cast<unsigned>(server.boundPort()));

    ServerPump pump{server};
    Hal hal;
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 500;
    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    ASSERT_TRUE(hal.hasRemoteConnection());
    ASSERT_FALSE(hal.hasRemoteGpio());
    auto* old_backend         = hal.backend();
    auto* old_session         = hal.session();
    const gpio::IGPIO* filler = M5_Hal.Gpio.getGPIO(0);
    ASSERT_NE(old_backend, nullptr);
    ASSERT_NE(old_session, nullptr);
    ASSERT_NE(filler, nullptr);
    for (size_t slot = 0; slot < gpio::GPIOGroup::kMaxEntries; ++slot) {
        ASSERT_OK_RESULT(hal.Gpio.addGPIO(filler, static_cast<types::gpio_slot_t>(slot)));
    }

    expose_gpio.store(true, std::memory_order_release);

    auto connected = hal.connect(remote_endpoint, cfg);
    ASSERT_FALSE(connected.has_value());
    EXPECT_EQ(connected.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(hal.backend(), old_backend);
    EXPECT_EQ(hal.session(), old_session);
    EXPECT_TRUE(hal.hasRemoteConnection());
    EXPECT_FALSE(hal.hasRemoteGpio());
    for (size_t slot = 0; slot < gpio::GPIOGroup::kMaxEntries; ++slot) {
        EXPECT_TRUE(hal.Gpio.hasGPIO(static_cast<types::gpio_slot_t>(slot)));
    }
    auto pumped = hal.pumpRemote();
    ASSERT_TRUE(pumped.has_value()) << "err=" << error::toString(pumped.error());
}

TEST_F(TcpRemoteServerE2E, HalKeepsRemoteOwnershipSnapshotAfterTransportCloses)
{
    char remote_endpoint[96];
    std::snprintf(remote_endpoint, sizeof(remote_endpoint), "tcp:127.0.0.1:%u",
                  static_cast<unsigned>(server.boundPort()));

    Hal hal;
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 200;
    {
        ServerPump pump{server};
        ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    }
    ASSERT_TRUE(hal.hasRemoteConnection());
    ASSERT_NE(hal.session(), nullptr);

    server.end();
    auto ping = hal.session()->ping();
    EXPECT_FALSE(ping.has_value());
    EXPECT_TRUE(hal.hasRemoteConnection());
}

TEST_F(TcpRemoteServerE2E, HalRemoteToLocalClearsOwnershipAndClosesOldProxy)
{
    char remote_endpoint[96];
    std::snprintf(remote_endpoint, sizeof(remote_endpoint), "tcp:127.0.0.1:%u",
                  static_cast<unsigned>(server.boundPort()));

    ServerPump pump{server};
    Hal hal;
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 200;
    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    ASSERT_TRUE(hal.hasRemoteConnection());

    auto old_bus = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(old_bus.has_value()) << "err=" << error::toString(old_bus.error());

    ASSERT_OK_RESULT(hal.connect("local"));
    EXPECT_FALSE(hal.hasRemoteConnection());

    auto stale = old_bus.value()->probe(0x08, ::m5::hal::v2::bus::WaitFor::ms(50));
    ASSERT_FALSE(m5hal_test_support::resultCompleted(stale));
    EXPECT_EQ(m5hal_test_support::resultOperation(stale), error::error_t::CLOSED);
}

TEST_F(TcpRemoteServerE2E, HalReconnectReclaimsRemoteGpioSlotWhenGroupIsFull)
{
    server.setConnectionSetupHandler(
        [](void*, remote::Server& srv) -> result_t<void> {
            srv.setGPIOGroup(M5_Hal.Gpio);
            return {};
        },
        nullptr);

    char remote_endpoint[96];
    std::snprintf(remote_endpoint, sizeof(remote_endpoint), "tcp:127.0.0.1:%u",
                  static_cast<unsigned>(server.boundPort()));

    ServerPump pump{server};
    Hal hal;
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 500;
    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    ASSERT_TRUE(hal.hasRemoteGpio());
    const auto old_slot       = hal.remoteGpioSlot();
    const gpio::IGPIO* filler = M5_Hal.Gpio.getGPIO(0);
    ASSERT_NE(filler, nullptr);

    size_t added = 0;
    for (size_t candidate = 0; candidate < gpio::GPIOGroup::kSlotCount && added < gpio::GPIOGroup::kMaxEntries - 1;
         ++candidate) {
        const auto slot = static_cast<types::gpio_slot_t>(candidate);
        if (slot == old_slot) {
            continue;
        }
        ASSERT_OK_RESULT(hal.Gpio.addGPIO(filler, slot));
        ++added;
    }
    ASSERT_EQ(added, gpio::GPIOGroup::kMaxEntries - 1);

    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    ASSERT_TRUE(hal.hasRemoteGpio());
    EXPECT_EQ(hal.remoteGpioSlot(), old_slot);
}

#if defined(M5HAL_TEST_REMOTE_ADOPTION_FAULTS)
TEST_F(TcpRemoteServerE2E, HalReconnectRollbackFailureQuarantinesAndPreservesOriginalError)
{
    char remote_endpoint[96];
    std::snprintf(remote_endpoint, sizeof(remote_endpoint), "tcp:127.0.0.1:%u",
                  static_cast<unsigned>(server.boundPort()));

    ServerPump pump{server};
    Hal hal;
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 500;
    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    ASSERT_TRUE(hal.hasRemoteConnection());
    ASSERT_EQ(hal.Services.size(), 1u);
    auto old_bus = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(old_bus.has_value()) << "err=" << error::toString(old_bus.error());

    using Step = Hal::RemoteAdoptionStep;
    hal.setRemoteAdoptionFaults(Step::AddNewService, error::error_t::OUT_OF_RESOURCE, Step::AddOldServiceRollback,
                                error::error_t::INVALID_STATE);
    auto replaced = hal.connect(remote_endpoint, cfg);
    ASSERT_FALSE(replaced.has_value());
    EXPECT_EQ(replaced.error(), error::error_t::OUT_OF_RESOURCE)
        << "rollback error must not mask the connection-swap error";
    EXPECT_FALSE(hal.hasRemoteConnection());
    EXPECT_FALSE(hal.hasRemoteGpio());
    EXPECT_EQ(hal.backend(), nullptr);
    EXPECT_EQ(hal.session(), nullptr);
    EXPECT_EQ(hal.Services.size(), 0u);
    auto idle_pass = hal.Services.runOnce();
    ASSERT_TRUE(idle_pass.has_value()) << "err=" << error::toString(idle_pass.error());
    EXPECT_FALSE(idle_pass.value());
    auto stale = old_bus.value()->probe(0x08, ::m5::hal::v2::bus::WaitFor::ms(50));
    ASSERT_FALSE(m5hal_test_support::resultCompleted(stale));
    EXPECT_EQ(m5hal_test_support::resultOperation(stale), error::error_t::CLOSED);
    auto pumped = hal.pumpRemote();
    ASSERT_FALSE(pumped.has_value());
    EXPECT_EQ(pumped.error(), error::error_t::NOT_CONNECTED);

    // Quarantine is a recoverable unbound state; consumed one-shot faults
    // must not poison a later clean connection.
    ASSERT_TRUE(waitForConnectionCount(server, 0u));
    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    EXPECT_TRUE(hal.hasRemoteConnection());
    EXPECT_NE(hal.backend(), nullptr);
}

TEST_F(TcpRemoteServerE2E, HalReconnectGpioRollbackFailureNeverLeavesDanglingRegistration)
{
    server.setConnectionSetupHandler(
        [](void*, remote::Server& srv) -> result_t<void> {
            srv.setGPIOGroup(M5_Hal.Gpio);
            return {};
        },
        nullptr);

    char remote_endpoint[96];
    std::snprintf(remote_endpoint, sizeof(remote_endpoint), "tcp:127.0.0.1:%u",
                  static_cast<unsigned>(server.boundPort()));

    ServerPump pump{server};
    Hal hal;
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 500;
    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    ASSERT_TRUE(hal.hasRemoteGpio());
    const auto slot = hal.remoteGpioSlot();

    using Step = Hal::RemoteAdoptionStep;
    hal.setRemoteAdoptionFaults(Step::AddNewService, error::error_t::OUT_OF_RESOURCE, Step::RemoveNewGpioRollback,
                                error::error_t::INVALID_STATE);
    auto replaced = hal.connect(remote_endpoint, cfg);
    ASSERT_FALSE(replaced.has_value());
    EXPECT_EQ(replaced.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_FALSE(hal.hasRemoteConnection());
    EXPECT_FALSE(hal.hasRemoteGpio());
    EXPECT_FALSE(hal.Gpio.hasGPIO(slot));
    EXPECT_EQ(hal.backend(), nullptr);

    ASSERT_TRUE(waitForConnectionCount(server, 0u));
    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    EXPECT_TRUE(hal.hasRemoteConnection());
    EXPECT_TRUE(hal.hasRemoteGpio());
}
#endif

TEST_F(TcpRemoteServerE2E, HalReconnectKeepsOldGpioPinStorageClosedAndDistinct)
{
    server.setConnectionSetupHandler(
        [](void*, remote::Server& srv) -> result_t<void> {
            srv.setGPIOGroup(M5_Hal.Gpio);
            return {};
        },
        nullptr);

    char endpoint[80];
    std::snprintf(endpoint, sizeof(endpoint), "127.0.0.1:%u", static_cast<unsigned>(server.boundPort()));
    char remote_endpoint[96];
    std::snprintf(remote_endpoint, sizeof(remote_endpoint), "tcp:%s", endpoint);

    ServerPump pump{server};
    Hal hal;
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 500;
    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    ASSERT_TRUE(hal.hasRemoteGpio());

    const auto old_number = types::makeGpioNumber(hal.remoteGpioSlot(), 0);
    auto old_result       = hal.Gpio.tryGetPin(old_number);
    ASSERT_TRUE(old_result.has_value());
    auto old_pin                = old_result.value();
    auto* old_port              = old_pin.getPort();
    const bool old_cached_level = old_pin.read();
    auto old_port_result        = hal.Gpio.getPort(hal.remoteGpioSlot(), 0);
    ASSERT_TRUE(old_port_result.has_value());
    auto old_port_access          = old_port_result.value();
    const uint32_t old_port_cache = old_port_access.port->readPort();

    ASSERT_OK_RESULT(hal.connect(remote_endpoint, cfg));
    ASSERT_TRUE(hal.hasRemoteGpio());
    auto new_result = hal.Gpio.tryGetPin(types::makeGpioNumber(hal.remoteGpioSlot(), 0));
    ASSERT_TRUE(new_result.has_value());
    EXPECT_NE(new_result.value().getPort(), old_port);
    auto new_port_result = hal.Gpio.getPort(hal.remoteGpioSlot(), 0);
    ASSERT_TRUE(new_port_result.has_value());
    EXPECT_NE(new_port_result.value().port, old_port_access.port);

    // The old pin is not silently rebound to the new device/session.  Its
    // connection is closed, so void operations are no-ops and reads retain
    // the final cache without dereferencing freed connection storage.
    old_pin.write(!old_cached_level);
    auto old_mode = old_pin.setMode(types::GpioMode::Output);
    ASSERT_FALSE(old_mode.has_value());
    EXPECT_EQ(old_mode.error(), error::error_t::CLOSED);
    EXPECT_EQ(old_pin.read(), old_cached_level);
    old_port_access.port->writePort(~old_port_cache, old_port_cache);
    EXPECT_EQ(old_port_access.port->readPort(), old_port_cache);
}

TEST(TcpRemoteStreamSoak, UartWriteCompletesBeyondCreditDriftWindow)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    uart::AccessConfig server_cfg{};
    server_cfg.write_timeout = m5::hal::v2::bus::WaitFor::ms(1000);
    RecordingUARTBus sink{101};
    uart::Accessor server_uart{sink, server_cfg};
    auto reg = server.registerUART(0, server_uart);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    constexpr size_t kTransferSize = 520 * 1024;
    std::vector<uint8_t> tx_data(kTransferSize);
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>(i & 0xFF);
    }

    data::MemorySource tx_src{tx_data.data(), tx_data.size()};
    uart::IBusConfig bus_cfg;
    uart::Bus_remote bus{session, 0, bus_cfg};
    uart::AccessConfig access_cfg{};
    access_cfg.write_timeout = m5::hal::v2::bus::WaitFor::ms(1000);
    uart::TxAccessor accessor{bus, access_cfg};

    // 520 KiB crosses the historical ~230 KiB credit-drift window while
    // exercising the real Server pending-stream executor, not a hand-rolled
    // drain harness.
    auto written = accessor.write(tx_src, tx_data.size());

    ASSERT_TRUE(written.has_value()) << "err=" << error::toString(written.error()) << " consumed=" << sink.bytes.size()
                                     << " remaining_src=" << (tx_src.eof() ? 0 : 1);
    EXPECT_EQ(written.value(), tx_data.size());
    EXPECT_TRUE(tx_src.eof());
    EXPECT_GT(sink.write_calls, 1u);
    ASSERT_EQ(sink.bytes.size(), tx_data.size());
    EXPECT_EQ(0, ::memcmp(sink.bytes.data(), tx_data.data(), tx_data.size()));
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
