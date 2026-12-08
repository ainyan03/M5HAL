// SPDX-License-Identifier: MIT
// =============================================================================
// M5HAL — HowToUseUART
//
// Minimal UART Bus / Accessor sketch. On Arduino, USB Serial is used for logs
// and Serial1 is lent to M5HAL as the UART bus.
//
// Pin defaults match a common M5Stack Core Port-C style wiring:
//   TX=17, RX=16
//
// To verify both transmit and receive without an external UART device, connect
// TX to RX with a jumper. The sketch periodically writes a line and reports any
// bytes echoed back through the loopback.
// =============================================================================

#if defined(ARDUINO)
#include <Arduino.h>
#elif defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif
#include <M5HAL_v2.hpp>

#include <memory>
#include <string.h>

namespace m5hal = m5::hal::v2;

constexpr int PIN_UART_TX = 17;
constexpr int PIN_UART_RX = 16;

#ifndef M5HAL_EXAMPLE_UART_DEVICE
#define M5HAL_EXAMPLE_UART_DEVICE "/dev/ttyUSB0"
#endif

#ifndef M5HAL_EXAMPLE_UART_BAUD_RATE
#define M5HAL_EXAMPLE_UART_BAUD_RATE 115200
#endif

// Shared owner, assigned in setup().
// For ownership model details, see HowToUse/I2C and README.
std::shared_ptr<m5hal::uart::IBus> uart_bus;

// Reuse one accessor for TX and RX. With separate tasks, give each task its
// own TxAccessor or RxAccessor on the same bus.
m5hal::uart::Accessor uart;

bool uart_ready         = false;
uint32_t tx_counter     = 0;
uint32_t last_send_msec = 0;

static void printError(const char* label, m5hal::error::error_t error)
{
    M5HAL_LOGE("app", "%s failed: %s (%d)", label, m5hal::error::toString(error), static_cast<int>(error));
}

static void writeLine(const char* text)
{
    // Outside an explicit scope, write opens and closes TX access for this
    // call. A successful write reports the bytes accepted by the driver.
    const size_t len = strlen(text);
    auto written     = uart.write(reinterpret_cast<const uint8_t*>(text), len);
    if (written.has_value()) {
        m5hal::console::printf("uart write: %u of %u bytes accepted\n", static_cast<unsigned>(written.value()),
                               static_cast<unsigned>(len));
    } else {
        printError("uart write", written.error());
    }
}

static void writeLineAndWaitForTx(const char* text)
{
    // Use a TX-only scope when you need to confirm that the accepted bytes
    // went out on the wire. finish() waits for the provider to drain TX and
    // reports the cleanup result separately from write().
    m5hal::bus::ScopedAccess scope{uart.tx()};
    if (!scope.has_value()) {
        printError("uart TX begin", scope.error());
        return;
    }
    writeLine(text);
    auto ended = scope.finish();
    if (!ended.has_value()) printError("uart TX finish", ended.error());
}

// Adapt uart.rx() to a data::Source with StreamSource or uart.tx() to a
// data::Sink with StreamSink. See UARTEcho and spec/design/data_io.md.
static void readEcho(void)
{
    auto readable = uart.readableBytes();
    if (!readable.has_value()) {
        printError("uart readableBytes", readable.error());
        return;
    }
    if (readable.value() == 0) {
        m5hal::console::print("uart read: no bytes (connect TX to RX for loopback)\n");
        return;
    }

    uint8_t rx[64] = {};
    size_t want    = readable.value();
    if (want > sizeof(rx)) {
        want = sizeof(rx);
    }

    auto r = uart.read(rx, want);
    if (!r.has_value()) {
        printError("uart read", r.error());
        return;
    }

    m5hal::console::printf("uart read: %u bytes: ", static_cast<unsigned>(r.value()));
    m5hal::console::write(rx, r.value());
    m5hal::console::print("\n");
}

// Line-oriented protocols (NMEA sentences, AT command responses, ...):
// readUntil collects one line inside a single RX lock window. The
// delimiter is INCLUDED in the result, so the last byte tells a
// complete line from a timeout-bounded partial one. A short count —
// including zero — is normal, not an error: just call again.
static void readLine(void)
{
    uint8_t line[80] = {};
    auto r           = uart.readUntil('\n', line, sizeof(line));
    if (!r.has_value()) {
        printError("uart readUntil", r.error());
        return;
    }
    const size_t n = r.value();
    if (n == 0) {
        m5hal::console::print("uart readUntil: no line yet\n");
    } else if (line[n - 1] == '\n') {
        m5hal::console::printf("uart line (%u bytes): ", static_cast<unsigned>(n));
        m5hal::console::write(line, n);
    } else {
        m5hal::console::printf("uart partial line (%u bytes, no delimiter yet)\n", static_cast<unsigned>(n));
    }
}

void setup()
{
    (void)m5hal::console::begin();
    m5hal::runtime::delayMs(300);
    m5hal::console::print("\n");
    m5hal::console::print("M5HAL HowToUseUART\n");
#if M5HAL_FRAMEWORK_HAS_POSIX
    m5hal::console::printf("device=%s baud=%u\n", M5HAL_EXAMPLE_UART_DEVICE,
                           static_cast<unsigned>(M5HAL_EXAMPLE_UART_BAUD_RATE));
#else
    m5hal::console::printf("TX=%d RX=%d baud=%u\n", PIN_UART_TX, PIN_UART_RX,
                           static_cast<unsigned>(M5HAL_EXAMPLE_UART_BAUD_RATE));
#endif
    m5hal::console::print("Connect TX to RX to see loopback bytes.\n");

    m5hal::uart::BusConfig bus_cfg;
#if !M5HAL_FRAMEWORK_HAS_POSIX
    bus_cfg.setPinTx(PIN_UART_TX).setPinRx(PIN_UART_RX);
#endif

#if defined(ARDUINO)
    // The lending code configures the native UART before sharing it.
#if defined(ARDUINO_ARCH_ESP32)
    Serial1.begin(M5HAL_EXAMPLE_UART_BAUD_RATE, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
#else
    Serial1.begin(M5HAL_EXAMPLE_UART_BAUD_RATE, SERIAL_8N1);
#endif
    auto acquired = m5hal::M5_Hal.UART.acquire(bus_cfg, m5hal::native::borrowed(Serial1));
#elif M5HAL_FRAMEWORK_HAS_POSIX
    auto acquired =
        m5hal::M5_Hal.UART.acquire(bus_cfg, m5hal::native::managed(m5hal::uart::NativePath{M5HAL_EXAMPLE_UART_DEVICE}));
#else
    // Keep UART0 available for the ESP-IDF console.
    auto device      = std::make_shared<m5hal::uart::Bus_espidf>();
    auto initialized = device->init(bus_cfg, m5hal::native::managed(m5hal::uart::NativePort{UART_NUM_1}));
    if (!initialized.has_value()) {
        printError("uart bus init", initialized.error());
        return;
    }
    m5hal::result_t<std::shared_ptr<m5hal::uart::IBus> > acquired{
        std::shared_ptr<m5hal::uart::IBus>{std::move(device)}};
#endif
    if (!acquired.has_value()) {
        printError("uart bus acquire", acquired.error());
        return;
    }
    uart_bus = acquired.value();

    auto acc_cfg = m5hal::uart::AccessConfig{}
                       .setBaudRate(M5HAL_EXAMPLE_UART_BAUD_RATE)
                       // Wait for the first byte, then for each subsequent byte. On timeout,
                       // a read succeeds with the bytes received so far, including zero.
                       .setFirstByteTimeout(m5hal::bus::WaitFor::ms(20))
                       .setInterByteTimeout(m5hal::bus::WaitFor::ms(5))
                       // Wait for TX buffer space. On timeout, write returns the bytes accepted
                       // so far, or TIMEOUT_ERROR if it accepted zero bytes.
                       .setWriteTimeout(m5hal::bus::WaitFor::ms(100));

    auto bound = uart.bind(*uart_bus);
    if (!bound.has_value()) {
        printError("uart bind", bound.error());
        return;
    }
    auto configured = uart.setConfig(acc_cfg);
    if (!configured.has_value()) {
        printError("uart config", configured.error());
        return;
    }

    uart_ready = true;
    writeLineAndWaitForTx("M5HAL UART hello\r\n");
    m5hal::runtime::delayMs(20);
    readEcho();
}

void loop()
{
    if (!uart_ready) {
        m5hal::runtime::delayMs(1000);
        return;
    }

    const uint32_t now = m5hal::runtime::millis();
    if (now - last_send_msec < 2000) {
        m5hal::runtime::delayMs(10);
        return;
    }
    last_send_msec = now;

    char line[48] = {};
    snprintf(line, sizeof(line), "M5HAL UART count=%lu\r\n", static_cast<unsigned long>(tx_counter++));
    writeLine(line);
    m5hal::runtime::delayMs(20);
    if ((tx_counter % 2) == 0) {
        readEcho();  // raw bytes: whatever arrived so far
    } else {
        readLine();  // one line via readUntil (delimiter included)
    }
}

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
extern "C" {
void loopTask(void*)
{
    setup();
    for (;;) {
        loop();
    }
}

void app_main()
{
    constexpr auto loop_core = portNUM_PROCESSORS > 1 ? 1 : 0;
    if (xTaskCreatePinnedToCore(loopTask, "loopTask", 8192, nullptr, 1, nullptr, loop_core) != pdPASS) {
        (void)m5hal::console::begin();
        printError("xTaskCreatePinnedToCore", m5hal::error::error_t::OUT_OF_RESOURCE);
    }
}
}
#elif M5HAL_FRAMEWORK_HAS_POSIX
int main()
{
    setup();
    for (;;) {
        loop();
    }
}
#endif
