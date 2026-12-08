// SPDX-License-Identifier: MIT
#ifndef M5_HAL_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_BACKEND_MASTER_GEN5_INL
#define M5_HAL_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_BACKEND_MASTER_GEN5_INL

#include "../../../../../hal/v2/log.hpp"
#include "i2c.hpp"

#if defined(ESP_PLATFORM) && M5HAL_ESPIDF_I2C_HAS_MASTER_GEN5

#include "backend_master_write_buffer.inl"
#include "master_stall_limit.hpp"
#include <hal/i2c_ll.h>
#if __has_include(<esp_clk_tree.h>)
#include <esp_clk_tree.h>
#endif

#include "../../detail/esp_err_map.hpp"

#include <driver/gpio.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
// The SCL timer's register representation is SoC-specific. Keep the target
// selection explicit even when FreeRTOS.h already included sdkconfig.h.
#if __has_include(<sdkconfig.h>)
#include <sdkconfig.h>
#endif

#include <climits>
#include <cstdint>

#include "../../../freertos/hal/runtime/time.hpp"

// i2c_master_multi_buffer_transmit exists from IDF v5.4. The gen5 window
// below that (5.2/5.3, where the bus-device driver already exists) has no
// automated build lane — the CI matrices pin v5.0 / 5.5 / 6.x and only the
// manual `local-ci.sh idf-matrix` covers it — so every use of the capability
// goes through this ONE macro: two hand-written version tests can drift
// apart, and a drift between the split-prefix declaration and the
// multi-buffer call would otherwise drop a split write's payload silently.
#define M5HAL_ESPIDF_I2C_GEN5_HAS_MULTI_BUFFER (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0))

namespace m5::hal::v2::i2c {

namespace {
namespace impl_espidf_gen5 {

// The shared write-buffer helper stays in the variant namespace
// (backend_master_write_buffer.inl); this TU-local alias keeps the
// `detail::` spelling working in the backend implementation below.
namespace detail = ::m5::variants::frameworks::espidf::hal::v2::i2c::detail;

stall_detail::HardwareLimits stallLimits(uint32_t source_hz)
{
#if defined(CONFIG_IDF_TARGET_ESP32) || defined(CONFIG_IDF_TARGET_ESP32S2)
    return {source_hz, I2C_LL_MAX_TIMEOUT, false};
#else
    return {source_hz, I2C_LL_MAX_TIMEOUT, true};
#endif
}

error::error_t mapEspErr(::esp_err_t err)
{
    switch (err) {
        case ESP_ERR_INVALID_STATE:
            // The gen5 sync driver returns this for ANY transaction that did
            // not reach DONE: on v5.x that folds NACK, SCL timeout,
            // arbitration loss and abort-recovery into one code (v6.0+ splits
            // the NACK case out as ESP_ERR_INVALID_RESPONSE below). These are
            // wire-level failures, not caller errors -- mapping them to
            // INVALID_ARGUMENT sent a real-bus diagnosis chasing argument
            // validation. I2C_BUS_ERROR is the closest truthful class the
            // return code allows.
            return error::error_t::I2C_BUS_ERROR;
        case ESP_ERR_NOT_FOUND:
            return error::error_t::I2C_NO_ACK;
        case ESP_ERR_INVALID_RESPONSE:
            // ESP-IDF v6.0+ reports a NACKed transfer with this code (v5.x
            // used ESP_ERR_INVALID_STATE, which is ambiguous with driver-state
            // errors and therefore not mapped to I2C_NO_ACK).
            return error::error_t::I2C_NO_ACK;
        default:
            return ::m5::variants::frameworks::espidf::detail::mapEspErrCommon(err, error::error_t::I2C_BUS_ERROR);
    }
}

::i2c_addr_bit_len_t addressBitLen(bool address_is_10bit)
{
#if SOC_I2C_SUPPORT_10BIT_ADDR
    return address_is_10bit ? I2C_ADDR_BIT_LEN_10 : I2C_ADDR_BIT_LEN_7;
#else
    // I2C_ADDR_BIT_LEN_10 is gated behind SOC_I2C_SUPPORT_10BIT_ADDR (absent on
    // targets without 10-bit support, and on esp32 IDF patches before it was
    // backported: v5.2.4 / v5.3.3 / v5.4.1). ensureDevice() rejects a 10-bit
    // request up front when the cap is missing, so we only reach 7-bit here.
    (void)address_is_10bit;
    return I2C_ADDR_BIT_LEN_7;
#endif
}

bool isValidAddress(const i2c::MasterAccessConfig& cfg)
{
    return cfg.address_is_10bit ? (cfg.address <= 0x03FFu) : (cfg.address <= 0x007Fu);
}

// The vendor accepts a per-transaction budget in signed milliseconds.
// Its internal mutex and event waits can each consume that budget.
result_t<int> transactionTimeoutMs(uint32_t timeout_ms)
{
    auto phase_budget = ::m5::hal::v2::detail::timeoutMsWithTickPhase(timeout_ms);
    if (!phase_budget.has_value()) {
        return m5::stl::make_unexpected(phase_budget.error());
    }
    const uint32_t with_phase = *phase_budget;
    if (with_phase > static_cast<uint32_t>(INT_MAX)) {
        return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    }
    auto converted = ::m5::hal::v2::detail::vendorMsToTicksFloor(static_cast<uint32_t>(with_phase));
    if (!converted.has_value() || pdMS_TO_TICKS(static_cast<uint32_t>(with_phase)) != *converted) {
        return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    }
    return static_cast<int>(with_phase);
}

result_t<uint32_t> completionBudgetMs(size_t prefix, size_t tx, size_t rx, uint32_t frequency, uint64_t stall_us)
{
    constexpr uint64_t kMarginUs = 20000;
    constexpr uint64_t kMaxUs    = static_cast<uint64_t>(INT_MAX) * 1000;
    // Allow three address bytes for a 10-bit repeated read, plus START,
    // repeated START and STOP or the two distinct START/STOP pairs.
    const uint64_t pulse_us   = stall_us + (1000000ull + frequency - 1) / frequency;
    const uint64_t max_pulses = (kMaxUs - kMarginUs) / pulse_us;
    uint64_t pulses           = 31;
    for (auto bytes : {prefix, tx, rx}) {
        if (pulses > max_pulses || bytes > (max_pulses - pulses) / 9) {
            return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
        }
        pulses += static_cast<uint64_t>(bytes) * 9;
    }
    return static_cast<uint32_t>((pulses * pulse_us + kMarginUs + 999) / 1000);
}

struct TransferTiming {
    uint32_t scl_wait_us;
    uint32_t completion_budget_ms;
    int vendor_timeout_ms;
    bool stall_degraded;
};

// Drop the timing calculation's temporaries before entering the blocking
// driver, whose stack also needs room for the task context saved on a wait.
__attribute__((noinline)) result_t<TransferTiming> prepareTransferTiming(const MasterAccessConfig& cfg,
                                                                         uint32_t stall_source_hz,
                                                                         bool independent_probe, size_t prefix_size,
                                                                         size_t tx_size, size_t rx_size)
{
    const bool is_probe  = prefix_size == 0 && tx_size == 0 && rx_size == 0;
    const auto limits    = stallLimits(stall_source_hz);
    uint32_t scl_wait_us = 0;
    // Borrowed handles hide the source rate. Bound SDK-default timers with
    // room for upward register quantization on supported controllers.
    uint64_t effective_stall_us = is_probe ? 40000u : 4000u;
    bool stall_degraded         = false;
    if (is_probe) {
        if (cfg.address_is_10bit) {
            return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
        }
        // IDF v5.5 esp_driver_i2c/i2c_master.c:1312 sets a fixed 20000 us
        // SCL timer for probe, independently of per-device scl_wait_us.
        // Independent probes have no stall setting. Ordinary empty data
        // transfers must compare an explicit request with that fixed timer,
        // including the classic ESP32 register's truncation.
        auto fixed = stall_detail::fixedVendorWait(limits, 20000);
        if (fixed.has_value()) effective_stall_us = fixed->microseconds();
        if (!independent_probe) {
            auto compared = stall_detail::fixedSetting(cfg.stall_limit, fixed);
            if (!compared.has_value()) {
                return m5::stl::make_unexpected(compared.error());
            }
            stall_degraded = *compared;
        }
    } else if (stall_source_hz == 0) {
        // A borrowed handle hides its clock. Omission keeps the SDK's
        // effective default; an explicit guarantee cannot be established.
        if (cfg.stall_limit) {
            return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
        }
    } else {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 2)
        const auto requested = cfg.stall_limit ? cfg.stall_limit : stall_detail::defaultRequest(limits);
        auto setting         = stall_detail::vendorSetting(limits, requested);
        if (!setting.has_value()) {
            return m5::stl::make_unexpected(setting.error());
        }
        scl_wait_us        = setting->vendor_us;
        effective_stall_us = setting->effective.microseconds();
#else
        auto fixed = stall_detail::fixedVendorWait(limits, 2000);
        if (fixed.has_value()) effective_stall_us = fixed->microseconds();
        auto compared = stall_detail::fixedSetting(cfg.stall_limit, fixed);
        if (!compared.has_value()) {
            return m5::stl::make_unexpected(compared.error());
        }
        stall_degraded = *compared;
#endif
    }
    const uint32_t wire_hz = is_probe ? 100000u : clampMasterClockHz(cfg.freq);
    auto budget            = completionBudgetMs(prefix_size, tx_size, rx_size, wire_hz, effective_stall_us);
    if (!budget.has_value()) return m5::stl::make_unexpected(budget.error());
    auto timeout = transactionTimeoutMs(*budget);
    if (!timeout.has_value()) return m5::stl::make_unexpected(timeout.error());
    return TransferTiming{scl_wait_us, *budget, *timeout, stall_degraded};
}

}  // namespace impl_espidf_gen5
}  // namespace

result_t<bus::WaitFor> Bus_espidf::maxStallLimit() const
{
    const auto limits = impl_espidf_gen5::stallLimits(_stall_source_hz);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 2)
    auto setting = stall_detail::vendorSetting(limits, std::nullopt);
    if (!setting.has_value()) {
        return m5::stl::make_unexpected(setting.error());
    }
    return setting->effective;
#else
    return stall_detail::fixedVendorWait(limits, 2000);
#endif
}

error::error_t Bus_espidf::attachBorrowedNative(::i2c_master_bus_handle_t bus_handle)
{
    if (!initializationAllowed(false)) {
        return error::error_t::INVALID_STATE;
    }
    if (bus_handle == nullptr) {
        return error::error_t::INVALID_ARGUMENT;
    }
    if (_bus_handle != nullptr) {
        auto closed = teardownBackend();
        if (closed.disposition != bus::CloseDisposition::Success) {
            return closed.error_code;
        }
    }
    _bus_handle = bus_handle;
    _owns_bus   = false;
    // The public borrowed handle does not expose its selected source clock.
    _stall_source_hz = 0;
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardownBackend();
        return initialized.error();
    }
    return error::error_t::OK;
}

result_t<void> Bus_espidf::init(const IBusConfig& config)
{
    // The portable config deliberately has no controller field. Let the
    // ESP-IDF gen5 driver choose any free HP controller so two independent
    // portable buses can coexist; explicit controller assignment belongs to
    // the logical allocation path below.
    return initBackend(config, detail_espidf_i2c::kPortableControllerAuto);
}

result_t<void> Bus_espidf::initBackend(const IBusConfig& config, int8_t controller, bool recovering)
{
    if (!initializationAllowed(false)) {
        return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (config.pin_scl < 0 || config.pin_sda < 0) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (_bus_handle != nullptr) {
        auto closed = teardownBackend();
        if (closed.disposition != bus::CloseDisposition::Success) {
            return m5::stl::make_unexpected(closed.error_code);
        }
    }
    _config = config;

    _controller_port                     = controller;  // cached for controllerId()
    ::i2c_master_bus_config_t bus_config = {};
    bus_config.i2c_port                  = controller;
    bus_config.scl_io_num                = static_cast<::gpio_num_t>(_config.pin_scl);
    bus_config.sda_io_num                = static_cast<::gpio_num_t>(_config.pin_sda);
#if M5HAL_ESPIDF_I2C_LP_POOL
    // clk_source / lp_source_clk share a union (driver/i2c_master.h): an
    // LP_I2C port needs the LP source clock, and assigning the HP member
    // here would just be reinterpreting the same bits under the wrong name
    // for that port -- so branch on which member to set instead of always
    // assigning clk_source.
    if (isLowPowerControllerForI2C(controllerId())) {
        bus_config.lp_source_clk = LP_I2C_SCLK_DEFAULT;
    } else {
        bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    }
#else
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
#endif
    bus_config.glitch_ignore_cnt = 7;
    // Keep the gen5 master in ESP-IDF's synchronous mode. Setting
    // trans_queue_depth > 0 switches the bus to the experimental async queue
    // path; that path is not compatible with i2c_master_probe(), reports bus
    // errors only through callbacks, and constrains async use to one active
    // device per bus. M5HAL therefore keeps hardware I2C synchronous and
    // reserves ServiceRunner-driven async for software I2C and other backends
    // whose state machine is fully owned by M5HAL.
    bus_config.trans_queue_depth = 0;
    // enable_internal_pullup applies uniformly regardless of HP vs. LP port
    // (i2c_master.c: `pull_up_enable = bus_config->flags.enable_internal_pullup`
    // is the same assignment either way; ESP-IDF v5.5.3 checked) -- no LP-
    // specific branch needed here. Hardware measurement on an LP_I2C-capable
    // chip confirms LP_I2C works with this flag set as-is.
    bus_config.flags.enable_internal_pullup = 1;

    auto err    = ::i2c_new_master_bus(&bus_config, &_bus_handle);
    auto mapped = impl_espidf_gen5::mapEspErr(err);
    if (error::isError(mapped)) {
        ::m5::variants::frameworks::espidf::detail::logDriverSetupFailure("i2c_new_master_bus", err, mapped);
        _bus_handle = nullptr;
        return m5::stl::make_unexpected(mapped);
    }
    _owns_bus        = true;
    _rebuild_pending = false;
    _stall_source_hz = 0;
#if __has_include(<esp_clk_tree.h>)
    // Same source and precision as i2c_select_periph_clock() in
    // esp_driver_i2c/i2c_common.c; the union also carries an LP source.
    if (::esp_clk_tree_src_get_freq_hz(static_cast<soc_module_clk_t>(bus_config.clk_source),
                                       ESP_CLK_TREE_SRC_FREQ_PRECISION_APPROX, &_stall_source_hz) != ESP_OK) {
        _stall_source_hz = 0;
    }
#endif
    // Only public initialization resets lifecycle state. A rebuilt driver
    // still needs idle verification before recovery can clear the wire fault.
    if (recovering) return {};
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardownBackend();
        return initialized;
    }
    return {};
}

bus::CloseOutcome Bus_espidf::teardownBackend(void)
{
    auto removed = removeDevice();
    if (!removed.has_value()) {
        return bus::CloseOutcome::partialOrUnknown(removed.error());
    }

    if (_bus_handle != nullptr && _owns_bus) {
        // Transactional teardown: clear the handle/ownership only after
        // the ESP-IDF delete succeeds (see gen4). On error keep them set so the
        // dtor / a retry can free the bus, and a swap keeps a usable old backend.
        auto mapped = impl_espidf_gen5::mapEspErr(::i2c_del_master_bus(_bus_handle));
        if (error::isError(mapped)) {
            return bus::CloseOutcome::partialOrUnknown(mapped);
        }
        _bus_handle            = nullptr;
        _owns_bus              = false;
        _rebuild_pending       = false;
        _stall_source_hz       = 0;
        auto released_identity = releaseNativeIdentity();
        if (!released_identity.has_value()) {
            return bus::CloseOutcome::partialOrUnknown(released_identity.error());
        }
        return bus::CloseOutcome::success();
    }
    _bus_handle            = nullptr;
    _owns_bus              = false;
    _rebuild_pending       = false;
    _stall_source_hz       = 0;
    auto released_identity = releaseNativeIdentity();
    if (!released_identity.has_value()) {
        return bus::CloseOutcome::partialOrUnknown(released_identity.error());
    }
    return bus::CloseOutcome::success();
}

result_t<void> Bus_espidf::removeDevice(void)
{
    if (_dev_handle == nullptr) {
        return {};
    }

    auto mapped = impl_espidf_gen5::mapEspErr(::i2c_master_bus_rm_device(_dev_handle));
    if (error::isError(mapped)) {
        return m5::stl::make_unexpected(mapped);
    }
    _dev_handle           = nullptr;
    _dev_addr             = 0;
    _dev_freq             = 0;
    _dev_scl_wait_us      = 0;
    _dev_address_is_10bit = false;
    return {};
}

// A wire-level fault (SCL-stretch timeout / bus error; NACK excluded, the
// driver drives a STOP for that case on its own) leaves residue in three
// places, each needing its own recovery step:
//  1. The wire may hold an unterminated transaction: the gen5 software-timeout
//     path only marks driver state and defers the FSM reset / clear-bus to the
//     *next* transaction, during which a listening slave keeps shifting in
//     whatever appears on the wire as continued transaction data. Reset (STOP +
//     clear pulses) immediately instead of leaving that window open.
//  2. i2c_master_bus_reset() is a hardware-FSM reset only -- the driver's
//     software state survives it. On SOC_I2C_STOP_INDEPENDENT targets (classic
//     ESP32) the gen5 driver never clears its contains_read flag once a read
//     ran, so after a fault burst every completion interrupt still re-enters
//     the driver's receive handler, which dereferences the current operation's
//     data pointer without a NULL guard -- measured on hardware as a
//     deterministic StoreProhibited (EXCVADDR=0) when a stretch-timeout burst
//     races transaction teardown. Rebuilding the bus is the only
//     application-level way to reset that state, so rebuild owned buses.
//  3. Idle/settle phases use independent finite recovery limits.
// A known reset/rebuild/idle failure is returned to the caller as Stuck.
result_t<void> Bus_espidf::recoverBusAfterWireFault(error::error_t mapped)
{
    if (mapped != error::error_t::TIMEOUT_ERROR && mapped != error::error_t::I2C_BUS_ERROR) {
        return {};
    }
    if (_bus_handle == nullptr) {
        return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    }
    // Reset errors describe recovery itself; INVALID_STATE here is not the
    // ambiguous transaction status that the wire mapper translates to BUS_ERROR.
    auto reset = ::m5::variants::frameworks::espidf::detail::mapEspErrCommon(
        ::i2c_master_bus_reset(_bus_handle), error::error_t::I2C_BUS_ERROR, error::error_t::INVALID_STATE);
    if (error::isError(reset)) {
        return m5::stl::make_unexpected(reset);
    }
    if (_owns_bus) {
        // Preserve the bus-operation default as well as wiring on rebuild.
        const auto config    = _config;
        const int controller = _controller_port;
        auto closed          = teardownBackend();
        if (closed.disposition != bus::CloseDisposition::Success) {
            return m5::stl::make_unexpected(closed.error_code);
        }
        auto rebuilt = initBackend(config, static_cast<int8_t>(controller), true);
        if (!rebuilt.has_value()) {
            _rebuild_pending = true;
            return m5::stl::make_unexpected(rebuilt.error());
        }
    }
    return confirmBusIdle();
}

result_t<void> Bus_espidf::confirmBusIdle()
{
    constexpr uint32_t kIdleWaitBudgetUs = 15000;
    constexpr uint32_t kIdlePollStepUs   = 50;
    constexpr uint32_t kSettleUs         = 2000;
    const uint64_t idle_started          = service::sharedNowUs();
    if (_config.pin_scl >= 0 && _config.pin_sda >= 0) {
        while (::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_scl)) == 0 ||
               ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_sda)) == 0) {
            if (service::sharedNowUs() - idle_started >= kIdleWaitBudgetUs) {
                return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
            }
            runtime::yield();
            runtime::delayUs(kIdlePollStepUs);
        }
    }
    runtime::delayUs(kSettleUs);
    return {};
}

result_t<void> Bus_espidf::ensureDevice(const i2c::MasterAccessConfig& cfg, uint32_t scl_wait_us)
{
#if !SOC_I2C_SUPPORT_10BIT_ADDR
    if (cfg.address_is_10bit) {
        // This target's I2C peripheral does not expose 10-bit addressing.
        return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    }
#endif
    bool clamped        = false;
    const uint32_t freq = clampMasterClockHz(cfg.freq, &clamped);
    if (_dev_handle != nullptr && _dev_addr == cfg.address && _dev_freq == freq && _dev_scl_wait_us == scl_wait_us &&
        _dev_address_is_10bit == cfg.address_is_10bit) {
        return {};
    }
    if (clamped) {
        M5HAL_LOGW("i2c", "I2C master clock %u Hz exceeds the peripheral ceiling; clamped to %u Hz",
                   static_cast<unsigned>(cfg.freq), static_cast<unsigned>(freq));
    }

    auto removed = removeDevice();
    if (!removed.has_value()) {
        return m5::stl::make_unexpected(removed.error());
    }

    ::i2c_device_config_t dev_config = {};
    dev_config.dev_addr_length       = impl_espidf_gen5::addressBitLen(cfg.address_is_10bit);
    dev_config.device_address        = cfg.address;
    dev_config.scl_speed_hz          = freq;
    // i2c_device_config_t::scl_wait_us was added to the bus-device API in IDF
    // v5.2.2 (backported into the v5.2 line); skip it on older patches.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 2)
    dev_config.scl_wait_us = scl_wait_us;
#endif

    auto err    = ::i2c_master_bus_add_device(_bus_handle, &dev_config, &_dev_handle);
    auto mapped = impl_espidf_gen5::mapEspErr(err);
    if (error::isError(mapped)) {
        _dev_handle = nullptr;
        return m5::stl::make_unexpected(mapped);
    }

    _dev_addr             = cfg.address;
    _dev_freq             = freq;
    _dev_scl_wait_us      = scl_wait_us;
    _dev_address_is_10bit = cfg.address_is_10bit;

    return {};
}

bool Bus_espidf::splitPrefixSupportedBackend(void) const
{
#if M5HAL_ESPIDF_I2C_GEN5_HAS_MULTI_BUFFER
    // i2c_master_multi_buffer_transmit chains raw buffers after ADDR|W,
    // so the base may deliver the prefix span unmerged and the dominant
    // register-write path stays copy-free.
    return true;
#else
    return false;
#endif
}

result_t<void> Bus_espidf::recoverAccessBackend(const bus::OperationRuntime&)
{
    if (_bus_handle != nullptr) return recoverBusAfterWireFault(error::error_t::I2C_BUS_ERROR);
    if (!_rebuild_pending) return m5::stl::make_unexpected(error::error_t::INVALID_STATE);

    const auto config = _config;
    auto rebuilt      = initBackend(config, static_cast<int8_t>(_controller_port), true);
    if (!rebuilt.has_value()) return rebuilt;
    return confirmBusIdle();
}

result_t<void> Bus_espidf::transferContiguousBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                                     const i2c::TransferDesc& desc, data::ConstDataSpan prefix,
                                                     data::ConstDataSpan tx, data::DataSpan rx)
{
    context.runtime.ending = bus::EndState::NotRun;
    const auto& cfg        = context.config;
    if (_bus_handle == nullptr) return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
    if (cfg.freq == 0 || !impl_espidf_gen5::isValidAddress(cfg)) {
        return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const bool have_tx = prefix.size != 0 || tx.size != 0;
    const bool have_rx = rx.size != 0;
    const auto timing  = impl_espidf_gen5::prepareTransferTiming(cfg, _stall_source_hz, desc.isIndependentProbe(),
                                                                 prefix.size, tx.size, rx.size);
    if (!timing.has_value()) return m5::stl::make_unexpected(timing.error());
    bool started = false;
    auto runWire = [&](auto&& call) -> result_t<void> {
        if (!started && bus::remainingTimeout(context.runtime, service::sharedNowUs()) == 0)
            return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
        started = true;
        recordTimeoutDegradation(false, timing->stall_degraded);
        context.runtime.ending     = bus::EndState::Unknown;
        const auto wire_started_us = service::sharedNowUs();
        const auto mapped          = impl_espidf_gen5::mapEspErr(call(timing->vendor_timeout_ms));
        if (error::isError(mapped)) {
            const bool recover = mapped == error::error_t::TIMEOUT_ERROR || mapped == error::error_t::I2C_BUS_ERROR;
            // The SDK can report the same status for a wire stall and for
            // its own wait expiring. Only a fault at or beyond this full
            // completion budget indicates the SDK watchdog was reached.
            const bool sdk_expired = recover && service::sharedNowUs() - wire_started_us >=
                                                    static_cast<uint64_t>(timing->completion_budget_ms) * 1000;
            auto recovered = recoverBusAfterWireFault(mapped);
            if (!recovered.has_value()) {
                context.runtime.ending       = bus::EndState::Stuck;
                context.runtime.ending_error = recovered.error();
                context.runtime.stage        = bus::TransferStage::Recover;
            } else if (recover) {
                context.runtime.ending = bus::EndState::Released;
            }
            return m5::stl::make_unexpected(sdk_expired ? error::error_t::IO_ERROR : mapped);
        }
        context.runtime.ending = bus::EndState::Released;
        return {};
    };
    if (!have_tx && !have_rx) {
        auto removed = removeDevice();
        if (!removed.has_value()) {
            return m5::stl::make_unexpected(removed.error());
        }
        return runWire([&](int timeout) { return ::i2c_master_probe(_bus_handle, cfg.address, timeout); });
    }
    auto ensured = ensureDevice(cfg, timing->scl_wait_us);
    if (!ensured.has_value()) {
        return ensured;
    }
    if (!have_rx) {
#if M5HAL_ESPIDF_I2C_GEN5_HAS_MULTI_BUFFER
        if (prefix.size > 0 && tx.size > 0) {
            ::i2c_master_transmit_multi_buffer_info_t buffers[2]{};
            buffers[0].write_buffer = const_cast<uint8_t*>(prefix.data);
            buffers[0].buffer_size  = prefix.size;
            buffers[1].write_buffer = const_cast<uint8_t*>(tx.data);
            buffers[1].buffer_size  = tx.size;
            return runWire(
                [&](int timeout) { return ::i2c_master_multi_buffer_transmit(_dev_handle, buffers, 2, timeout); });
        }
#else
        if (prefix.size > 0) {
            return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
#endif
        const auto only = prefix.size > 0 ? prefix : tx;
        return runWire([&](int timeout) { return ::i2c_master_transmit(_dev_handle, only.data, only.size, timeout); });
    }
    if (!have_tx) {
        return runWire([&](int timeout) { return ::i2c_master_receive(_dev_handle, rx.data, rx.size, timeout); });
    }
    data::ConstDataSpan tx_all = prefix.size > 0 ? prefix : tx;
    impl_espidf_gen5::detail::TempWriteBuffer merged;
    if (prefix.size > 0 && tx.size > 0) {
        data::MemorySource payload{tx};
        auto built = merged.build(prefix, &payload, tx.size);
        if (!built.has_value()) {
            return m5::stl::make_unexpected(built.error());
        }
        tx_all = {merged.data(), merged.size()};
    }
    if (cfg.use_restart) {
        return runWire([&](int timeout) {
            return ::i2c_master_transmit_receive(_dev_handle, tx_all.data, tx_all.size, rx.data, rx.size, timeout);
        });
    }
    auto written =
        runWire([&](int timeout) { return ::i2c_master_transmit(_dev_handle, tx_all.data, tx_all.size, timeout); });
    if (!written.has_value()) {
        return written;
    }
    return runWire([&](int timeout) { return ::i2c_master_receive(_dev_handle, rx.data, rx.size, timeout); });
}

}  // namespace m5::hal::v2::i2c

#endif

#endif
