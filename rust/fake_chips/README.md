# fake_chips

**These are fake chips: software stand-ins for every part on the flight computer, made so
the real drivers can be tested entirely in software, with no hardware.**

They were written with Claude (Anthropic's AI assistant) for this project.

## What a fake chip is

A fake chip behaves like the real part on the wire. The real driver sends it the same
bytes it would send the real chip (register writes, commands, reads) and gets the same
kind of bytes back. The driver can't tell the difference.

The values in those bytes come from a `Physics` struct: acceleration, rotation, pressure,
temperature, magnetic field and GPS position at this instant. The simulator (`rust/sim`)
fills it from an OpenRocket flight each loop pass. Each fake chip encodes those values
the way the real silicon would.

```text
OpenRocket CSV -> Physics -> fake chip registers -> bus -> real driver -> flight code
```

If the number that comes out of the driver matches the number OpenRocket put in, the
driver works. If the driver has a bug (wrong byte order, wrong scale, bad calibration
math, reading before a conversion finishes), the round trip fails.

## The chips

| Real part | Fake | Bus | Real driver it tests | What the fake models |
|---|---|---|---|---|
| LSM6DSOX IMU | `Lsm6dsox` | I2C 0x6A | `drivers::lsm6dsox` | WHO_AM_I, accel/gyro full-scale from the control registers the driver writes, power-down reads 0, auto-increment (IF_INC), 16-bit saturation |
| MS5611 barometer | `Ms5611` | I2C 0x77 | `drivers::ms5611` | reset, factory calibration PROM, pressure/temperature conversions encoded by running the datasheet formula backwards (including the low-temperature terms), conversion time (reads 0 if fetched too early), result captured when the conversion starts |
| H3LIS331DL high-g accel | `H3lis331dl` | I2C 0x18 | `drivers::h3lis331dl` | 12-bit left-justified output, range from CTRL4, sub-address auto-increment |
| LIS3MDL magnetometer | `Lis3mdl` | I2C 0x1C | `drivers::lis3mdl` | range from CTRL2, continuous-conversion mode required |
| SX127x LoRa radio | `Sx127x` | SPI | `drivers::sx127x` | VERSION, LoRa bit only changes in sleep, FIFO, IRQ flags cleared by writing 1s, frequency and power from the registers, every transmitted packet recorded, TX_DONE after the real LoRa time on air |
| u-blox M8Q GPS | `FakeGps` | UART | `drivers::ublox` | `$GNGGA` sentences from the position (1 Hz at power-on), UBX config messages ACKed (NAKed if the checksum is wrong), CFG-RATE changes the fix rate (10 Hz flight config, power-save rate) |
| Pyro channel + e-match | `pins::igniter` | GPIO | `drivers::pyro` | continuity input high while an e-match is connected, fire output, e-match burns open after current flows (default 20 ms), can be left disconnected |
| SD card | `sd::FakeSdCard` | `Storage` trait | `flight::sd_log` | the in-memory card from `drivers::sd::mem`: data only survives after flush/close, like a real card losing power |

Also included:
- **`FakeI2c` and `FakeSpi`:** the buses. They implement the standard `embedded-hal`
  traits, so the drivers run unchanged. A wrong I2C address is not acknowledged.
- **`SimDelay`:** a delay that advances the simulated clock. When a driver waits, for
  example for a conversion or a reset, the chip sees that time pass.
- **`pins::FakeOutputPin`:** a GPIO output, used for the beeper and the radio reset pin.
  It logs every edge with a timestamp.

Fakes that the driver owns (the radio and the GPS) hand out a shared log handle (`log()`).
The simulator can read what they did, such as packets sent or messages ACKed, while the
driver still owns them.

## Not modelled (yet)

- **Radio:** no receive, no DIO0 interrupt pin, and the reset pin doesn't clear registers.
- **GPS:** no baud-rate change, no time to first fix, and GGA is the only sentence.
- **Magnetometer:** the field is whatever the simulator puts in `Physics`. `rust/sim`
  rotates Earth's field by the rocket's tilt and roll.
- **High-g bus:** I2C here. Check whether the board wires it on SPI.
- **Failures:** bus hangs, garbage bytes and dropouts are not built in yet. They're the
  next step, for testing Strangelove's fault handling.

## How to use it

Run a flight on a board made entirely of fake chips:

```sh
cd rust
cargo run -p sim -- ../OpenRocket/MyRocket_sensors.csv --profile S --drivers
```

This prints the flight events plus what the board did: radio packets, GPS fixes, which
e-matches fired, and the SD log size. It also writes the SD card's flight log and a CSV of
every radio packet next to the input.

Tests:

```sh
cargo test -p fake_chips    # each fake chip driven by its real driver
cargo test -p sim           # whole flights through the fake board
```

In your own code:

```rust
use fake_chips::*;
use drivers::bus::I2cBus;
use drivers::ms5611::Ms5611Driver;

let w = world(Physics { pressure_mbar: 950.0, ..Default::default() });
let bus = I2cBus::new(FakeI2c::new(Ms5611::ADDR, Ms5611::default(), w.clone()), Ms5611::ADDR);
let mut baro = Ms5611Driver::new(bus, &mut SimDelay(w.clone())).unwrap();
w.borrow_mut().now_us += 9090;       // one sample period later
let pressure = baro.poll().unwrap(); // Some(95000): 0.01 mbar units
```

## Sources

The register maps and formulas come from each part's datasheet: LSM6DSOX, MS5611-01BA03,
H3LIS331DL, LIS3MDL, SX1276/77/78, u-blox M8 receiver description, and Semtech AN1200.13
(LoRa time on air). They were written separately from the drivers so the two check each
other: a mistake in one shows up as a mismatch against the other.
