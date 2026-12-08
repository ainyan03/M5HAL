# examples/v2/HowToUse — v2 API examples

Follow each
example's source comments for setup details; use the linked specification for
design and lifetime rules. Arduino sketches print progress at 115200 baud. POSIX builds of the UART examples use `/dev/ttyUSB0` by default.
Set `M5HAL_EXAMPLE_UART_DEVICE` in the build to choose a different serial path.
I2C, SPI, and UART have Arduino, standalone ESP-IDF, and POSIX build configurations.
I2CBackendSelect has Arduino and standalone ESP-IDF builds. I2SAudio requires an ESP32 board and codec.
The standalone ESP-IDF entry point runs `setup()` and `loop()` on core 1 when available, or core 0 on single-core targets.

| Example | Required hardware / wiring | Expected result |
|---|---|---|
| [I2C](I2C/) | I2C device; ESP32 SDA=21, SCL=22 or ESP32-S3 SDA=8, SCL=9 | Scans the bus, selects the first responder, and reports register reads |
| [I2CBackendSelect](I2CBackendSelect/) | ESP32; SDA=21, SCL=22 | Initializes the selected portable, logical, borrowed, or direct I2C implementation |
| [I2CRegistry](I2CRegistry/) | ESP32; no I2C device required | Reports shared-bus identity and allocation results for several wiring intents |
| [SPI](SPI/) | ESP32 SCLK=18, MOSI=23, MISO=19, D/C=27, CS=14; ESP32-S3 SCLK=12, MOSI=11, MISO=13, D/C=9, CS=10 | Emits writes and framed transfers for observation with a logic analyzer |
| [UART](UART/) | ESP32; jumper TX=17 to RX=16 | Sends periodic lines and receives them through loopback |
| [UARTEcho](UARTEcho/) | ESP32 + external UART peer; peer TX→16, peer RX←17, shared GND | Echoes peer bytes and reports the running byte count |
| [I2SAudio](I2SAudio/) | M5Stack Core2 V1.1 built-in speaker; CoreS3 wiring is included but unverified | Plays a 440 Hz sine wave |
| [Bytecode](Bytecode/) | M5Stack Core BASIC, no external wiring | Buttons A/B/C run GPIO, I2C, and SPI bytecode sequences |
| [Remote](Remote/) | POSIX PC + ESP32 running `examples/v2/RemoteServer/`; USB serial | Connects, scans remote I2C, reads GPIO, then prints `Done.` |
| [RemoteI2S](RemoteI2S/) | POSIX PC + ESP32 RemoteServer with Core2-class speaker wiring; USB serial or TCP | Connects, acquires remote I2S, and streams a tone |

The remote device can instead use
[`RemoteServerTCP`](../RemoteServerTCP/) for TCP. Protocol-level validation
lives in [`RemoteTest`](../RemoteTest/); it is a test harness rather than a
HowToUse example.

For API contracts, start at the [specification map](../../../spec/README.md).
The [Bus / Accessor specification](../../../spec/design/bus_accessor.md)
covers ownership and locking, [variants](../../../spec/design/variants.md)
covers provider selection, and [remote](../../../spec/design/remote.md) covers
connection lifetime.

Device settings have defaults, for example `i2c::MasterAccessConfig cfg;`.
Calls such as `dev.beginAccess()` and `bus::ScopedAccess scope{dev}` acquire
ownership using `cfg.lock_wait` (infinite by default). To give up on the shared
bus after 1 ms, use `cfg.setLockWait(bus::WaitFor::ms(1))`. An explicit wait on
`beginAccess` or `ScopedAccess` overrides acquisition. Use the bus-specific I/O
and I2C stall settings to control those waits.
Check `scope.has_value()` for acquisition and read `scope.error()` on failure.
One-shot calls return the data result. Use an explicit Access and check the
result of `finish()` to see cleanup errors in the same call sequence.
I2C `bus->probe(address)` waits indefinitely to acquire the bus. Pass a
`bus::Wait` as the second argument for a bounded acquisition wait.
Slave `beginAccess()` tries the lock once and returns `BUSY` on contention.
Pass a `bus::Wait` to wait for the lock. Slave `endAccess()` uses
`SlaveBusConfig::end_wait` (1000 ms by default). Reacquiring a bus or channel
owned by the current task returns `INVALID_STATE`, even through another accessor.
