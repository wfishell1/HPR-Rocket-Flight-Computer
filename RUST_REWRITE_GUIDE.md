# HPR Rocket Flight Computer: Code Walkthrough & Rust Rewrite Plan

This document explains how this repo is organized, how the flight software runs from power-on to landing, and what it would take to rewrite it in Rust.

---

## Background: Arduino in 30 seconds

**Arduino** is a family of microcontroller boards plus the software used to program them. The language is C++ with helper functions (`digitalWrite()`, `analogRead()`, `delay()`), and source files end in `.ino`. This repo targets the **Teensy**, a faster Arduino-compatible board made by PJRC.

Every Arduino program has the same shape, with no operating system and no user-written `main()`:

```cpp
void setup() {   // runs once at power-on
}

void loop() {    // runs over and over, forever
}
```

All `.ino` files in one folder are compiled together as one program, so functions in `SD.ino` can be called from `Event_Logic.ino` without any `#include`.

---

## Part 1: Repo layout

```
HPR-Rocket-Flight-Computer/
├── Main Code/        ← firmware that flies in the rocket (Teensy, ~10,600 lines C++)
├── Ground Station/   ← firmware for the handheld receiver (~2,100 lines)
├── Parser/           ← Python scripts to plot flight data afterward (~1,300 lines)
├── Build Photos/     ← pictures of the hardware
└── Operations Flow Chart.docx
```

### What each file in `Main Code/` does

| File | Job |
|---|---|
| `HPR_Rocket_Flight_PC_V4_7_2.ino` | The main file: `setup()`, `loop()`, pyro firing, battery reads, the beeper |
| `declarations.h` | Nearly all the global state as structs: `events`, `fltTime`, `accel`, `gyro`, `baro`, `gnss`, `radio`, `settings`, `pins`, `eeprom` |
| `Event_Logic.ino` | `checkEvents()`, the flight decisions (liftoff, burnout, staging, apogee, main deploy, touchdown) |
| `Device_Mgmt.ino` | `setPolyMorphs()` picks which sensor driver to use, based on a number in the settings |
| `Device_Drivers.ino` | Register-level drivers for about 20 sensor chips |
| `Device_Drivers_External.ino` | Hooks for plugging in third-party sensor libraries |
| `Bus_Mgmt.ino` | Low-level I2C/SPI read and write helpers shared by all the drivers |
| `Calibration.ino` | Accelerometer, magnetometer and barometer calibration, plus orientation detection |
| `Rotation.ino` | Gyro integration with quaternions, canard steering, return-to-base (experimental) |
| `Speed_Trig.ino` | Fast lookup-table versions of sin, cos and atan |
| `SD.ino` | Reads settings from the SD card and writes the flight log |
| `Telemetry.ino`, `SX127X_Driver.ino`, `RFDx_Driver.ino` | Builds radio packets and drives the LoRa chip |
| `UBLOX_GNSS_Config.ino` | Sends configuration messages to the u-blox GPS |
| `Infilght_Recover.ino` | `rapidReset()`: resumes the flight if the board loses power mid-air |
| `Settings.txt` / `EEPROMsettings.txt` | User config files that live on the SD card |

### Suggested reading order

1. `README.txt`: what the system does and what hardware it uses
2. `Main Code/declarations.h`: the shared state
3. `Main Code/HPR_Rocket_Flight_PC_V4_7_2.ino`: `setup()` (line 191) and `loop()` (line 1044)
4. `Main Code/Event_Logic.ino`: the flight decisions
5. `Rotation.ino`, `Speed_Trig.ino`, `SD.ino`, `Telemetry.ino` as needed
6. `Main Code/Settings.txt`: the user-configurable options

---

## Part 2: Overall flow

### `setup()`: runs once at power-on

```
Power on
  │
  ├─ Did we reset mid-flight? (EEPROM lastEvent says "in flight")
  │     └─ yes → rapidReset(): restart sensors, reopen the SD file, jump straight back into the flight
  │
  ├─ beginSD(), then load EEPROMsettings.txt and Settings.txt from the SD card
  ├─ Read pin and sensor choices from EEPROM
  ├─ Set every pyro fire pin LOW (safety)
  ├─ Test-mode button held? → bench-test mode (prints over USB, simulated flight)
  ├─ setPolyMorphs(): point getAccel/getGyro/getBaro… at the right chip drivers
  ├─ Start the sensors; a critical sensor failure stops here with an alarm beep
  ├─ Start the radio
  ├─ Clamp settings to safe limits (e.g. main deploy 100–1500 ft, fire time 0.2–1.0 s)
  ├─ Load calibration offsets and orientation
  ├─ createNextFileSD(): open a new flight log
  ├─ checkPyroContinuity() and beep the result
  └─ Wait for the rocket to be held vertical, then enter loop()
```

### `loop()`: runs thousands of times per second

Each pass through the loop does this, in order:

```
1. SAMPLE SENSORS (only the ones whose timer is due)
     accel → gyro → high-G accel → barometer → magnetometer → pyro continuity

2. LIFTOFF DETECTION
     if accel.z > gTrigger → record the time, switch the radio to the fast in-flight rate,
     turn on the live-pyro alarm, save the base altitude to EEPROM

3. IF IN FLIGHT:
     a. compute dt (microseconds since the last loop)
     b. smooth the high-G accelerometer with a moving average
     c. choose an accelerometer (switch to high-G if the normal one is saturated)
     d. integrate acceleration → velocity → altitude
          · accelVel/accelAlt: accelerometer only
          · fusionVel/fusionAlt: accelerometer blended with the barometer (sensor fusion)
     e. integrate the gyro → rotation (quaternions)
     f. checkEvents() ← THE BRAIN (see below)
     g. move the canards if stabilization is enabled
     h. read the battery voltage
     i. writeSDflightData() if any sensor has new data
     j. at touchdown or timeout: close the file, turn pyros off,
        and start beeping the max altitude and speed

4. RADIO: a timer interrupt sets buildPkt; the loop then builds and sends the packet
5. BEEPER: non-blocking state machine (continuity codes, alarms, max-altitude readout)
6. GPS: feed serial bytes into TinyGPS++, update position, correct sea-level pressure
```

### `checkEvents()`: the flight state machine

```
PRE-LIFTOFF
   │ accel > trigger
   ▼
LIFTOFF ──(dropped back below the trigger within 0.25–0.5 s?)──► false-trigger reset, back to pre-liftoff
   │ accel.z ≤ 0
   ▼
BURNOUT ──(accel rises again within ~0.1 s = motor "burp")──► back to LIFTOFF
   │
   ├─[2-stage]  separation delay → fire 'B' → delay → tilt and altitude OK? → fire 'I' (sustainer)
   ├─[airstart] delay → tilt and altitude OK? → fire '1', then '2'
   │
   ▼  apogee = accelVel < -10  OR  baro says descending  OR  fusionVel < 0
APOGEE → wait apogeeDelay → fire 'A' (drogue)
   │ baro altitude < mainDeployAlt, at least 1 s later
   ▼
MAIN DEPLOY → fire 'M'
   │ barometer steady and below 150 ft
   ▼
TOUCHDOWN (or TIMEOUT once rcdTime has passed)
```

Each event also does some bookkeeping:

- **EEPROM:** it writes `radio.event` there, so `rapidReset()` knows where the flight left off after a power loss.
- **Pyros:** `firePyros()` sets the pin HIGH, and a later loop turns it off after `fireTime`.

### Two design patterns worth knowing

1. **Everything is a global variable.** Functions communicate by changing shared structs instead of passing arguments.
2. **Flight state is about 25 separate `bool` flags** (`events.liftoff`, `events.apogee`, …), not a single "current state" variable.

These two patterns are the biggest thing a Rust rewrite would change.

---

## Part 3: Rust rewrite plan

### How the main pieces would translate

| C++ today | Rust equivalent |
|---|---|
| Arduino `setup()`/`loop()` with `micros()` timers | **RTIC** or **Embassy** tasks (e.g. accel at 1000 Hz, baro at 100 Hz, radio at 20 Hz) |
| Teensy core, `pinMode`, `digitalWrite` | `teensy4-bsp` / `imxrt-hal` |
| `Wire` / `SPI` + `Bus_Mgmt.ino` | `embedded-hal` I2C/SPI traits, with `embedded-hal-bus` to share a bus between devices |
| Function pointers in `setPolyMorphs()` | A trait such as `trait Imu { fn read(&mut self) -> Accel; }` with one implementation per chip |
| About 25 `bool` event flags | `enum FlightPhase { Pad, Boost, Coast, Apogee, Drogue, Main, Landed }` |
| Global structs | State owned by tasks and passed explicitly (RTIC `#[shared]` / `#[local]`) |
| `EEPROM.h` | Flash storage via `imxrt-hal`, or a small external EEPROM chip |
| SdFat | `embedded-sdmmc` (much slower; see risks below) |
| TinyGPS++ | The `nmea` or `ublox` crates |
| PWMServo | `imxrt-hal` PWM |
| `Settings.txt` parsing | Hand-written parser, or `serde` with a `no_std` format |

### Phases

**Phase 0: Reduce the scope (do this first).**

- Support only the Teensy 4.1.
- Pick one sensor per role: LSM6DSOX, LIS3MDL, H3LIS331DL, MS5611, a u-blox M9N, and an RFM95/96.
- That alone removes most of `Device_Drivers.ino` and all the `#if defined(...)` board branches.

**Phase 1: Port the pure logic (no hardware, testable on your laptop).**

- The event state machine from `Event_Logic.ino`.
- The integration and sensor-fusion code from `loop()`.
- The quaternion rotation from `Rotation.ino`.
- Telemetry packet encoding from `Telemetry.ino`.
- Testing: write a replay harness that feeds real flight CSV logs through it, and check it fires at the same moments the C++ code did. This is the most valuable step.

**Phase 2: Bring up the hardware, one piece at a time.**

1. Blink an LED, then print over USB serial.
2. Sensor drivers: use an existing crate where possible and port the C++ driver where not (H3LIS331DL and probably MS5611).
3. Pyro outputs and continuity sensing, behind a type that only allows firing when the flight state says it's safe.
4. SD logging. Start this early because it's the riskiest part.
5. The LoRa radio (the `sx127x_lora` crate, or a port of `SX127X_Driver.ino`, which is about 420 lines).
6. GPS: parsing plus the u-blox configuration messages.

**Phase 3: Add the remaining features.**

- Settings file, calibration mode, beeper codes, bench-test mode, in-flight recovery.
- Skip canards and return-to-base. They're unfinished in the original anyway.

**Phase 4: Validate.**

- Bench tests, then hardware-in-the-loop tests (fake sensor data driving real hardware).
- Then fly as a **passenger** next to a commercial altimeter that handles the actual deployment.

### Rough size

The core of a reduced Rust version is about 4,000–6,000 lines. Expect weeks to months of part-time work, depending on how comfortable you get with embedded Rust.

### Main risks

1. **SD logging speed.** The original logs about 50,000 values per second as text through SdFat with large buffers. `embedded-sdmmc` likely can't match that. You'd probably switch to binary log records and/or DMA (letting the hardware copy data in the background).
2. **Timing.** The current code runs everything in one tight loop. With RTIC you'd use interrupt-driven tasks, which is better but means rethinking timing from scratch.
3. **Trust.** The C++ version has more than 250 flights behind it. Yours starts at zero.

### Things in the current code that a Rust rewrite would catch

These are real issues in the current code, and they show why the typed approach helps:

- **`Event_Logic.ino`, airstart-1 "no fire, rotation limit" case:** it sets `postFlightCode = NoFire_Rotn_Limit; radio.event = 18;`. Every sibling branch has those the other way round (`postFlightCode = 3; radio.event = NoFire_Rotn_Limit`), so the values look swapped. With Rust enums the two fields would have different types, and this wouldn't compile.
- **The touchdown-position GPS check** (end of `loop()`): `events.mainDeploy || !events.touchdown || !events.timeOut` is true almost all the time. It was probably meant to use `&&`. A single `FlightPhase` enum makes this kind of mistake much harder.

### Recommended next step

Set up a Rust workspace containing a laptop-testable `flight-logic` crate. Port `checkEvents()` and the fusion math into it, then write a replay test against a real flight log from this computer.

---

## Part 4: Using strangelove, and adding Teensy 4.1 support

### What strangelove is

Strangelove (`strangelove-master.zip`) is a small (~5,100 lines), experimental Rust async runtime for microcontrollers. It builds on Embassy (`embassy-time`, `embassy-sync`) and adds:

| Feature | What it does | Where |
|---|---|---|
| **Preemptive async tasks** | A normal task gets a 1 ms time slice. If it never reaches an `await`, SysTick interrupts it so other tasks can run. Standard Embassy can't do this. | `executor/src/task.rs`, `arch/src/cortex_v7m.rs` |
| **`Critical` priority** | A `Critical` task is never preempted and runs until it yields. | `executor/src/lib.rs` |
| **Typed mailboxes** | Messages between tasks are encoded to bytes and validated on receive (`check_and_decode`). Tasks declare `#[sends(X)]` / `#[receives(X)]`. | `kernel/src/mailbox.rs` |
| **Per-task logging** | Each task gets its own `defmt` RTT channel. | `sys/src/logging.rs` |
| **Mock board + hardware-in-the-loop CI** | Runs on a Mac, and CI flashes real boards and checks their output. | `xtask/`, `.github/workflows/ci.yml` |

### Why it fits this flight computer

The C++ firmware is one big `loop()`, so a slow SD write, a GPS burst or a hung sensor delays event detection and pyro timing. The author lists "stuck-in-a-loop detection and breakout" as a TODO. Strangelove's model addresses this directly:

```
#[static_task] Critical   flight_logic   ← checkEvents(), fusion, pyros. Never preempted.
#[static_task] High       sensors        ← IMU/baro/high-G sampling
#[static_task] Normal     sd_logger      ← can stall on the SD card without hurting flight logic
#[static_task] Normal     telemetry      ← LoRa packets
#[static_task] Low        gps, beeper

mailbox_channel!(SAMPLES: …)   sensors      → flight_logic
mailbox_channel!(LOG: …)       flight_logic → sd_logger
mailbox_channel!(TELEM: …)     flight_logic → telemetry
```

### Current limitations (as of this review)

- Only one board is supported: the nRF52840 DK.
- The scheduler is a TODO (`executor.rs`: `/* (TODO) SCHEDULER WOULD BE HERE */`). Priorities only mean "Critical or not"; `High` and `Low` don't change the run order.
- It builds only on a pinned nightly Rust compiler (`rust-toolchain.toml`).
- Every task gets a fixed 40 KB stack (`kernel/src/task.rs`).
- There's no MPU memory isolation between tasks. Preemption protects timing, not memory.
- The `xtask` tool is marked "fully llm generated and … unaudited".

### What a Teensy 4.1 port needs

The Teensy 4.1 (i.MX RT1062, Cortex-M7) is the same ARMv7-M architecture as the nRF52840 (Cortex-M4F), so the context-switch design carries over. The missing pieces:

**1. Board crate (`boards/pjrc/teensy41/`).**
- The nRF board crate is just a `memory.x`. The i.MX RT1062 also needs a FlexSPI boot header and image vector table before it will run code.
- Use the `imxrt-rt` crate (what `teensy4-bsp` uses) to generate the linker script and boot header, instead of writing them by hand.
- Add a `teensy41` feature to `platform`, `runtime` and `boards`, alongside `nrf52840`.

**2. Clock speed fix for preemption.**
- `arch/src/cortex_v7m.rs` (`enable_systick`) hardcodes `64 * timeslice`, assuming a 64 MHz clock.
- The Teensy runs at 600 MHz, so time slices would be about 10× too short.
- Pass the real clock speed in from each board instead.

**3. Embassy time driver for the i.MX RT1062.**
- `embassy_time` (`Timer::after(...)`) needs a time driver for each chip. No mature one appears to exist for the RT1062; existing Teensy 4.1 Rust projects use RTIC.
- Write one (~100–200 lines) on a GPT or PIT timer from `imxrt-hal`, using the `time_driver_impl!` pattern other chips use.
- It has to count ticks, handle counter wraparound, and fire alarms that wake tasks. Bugs show up as tasks that sleep forever or wake randomly.

**4. Flashing and logging without a debug probe.**
- Strangelove flashes with `probe-rs` and logs with `defmt` over RTT. Both need an SWD probe.
- The Teensy 4.1 doesn't expose its SWD pins. It's flashed over USB with `teensy_loader_cli`.
- Add a Teensy flasher to `xtask`: convert ELF to HEX, then run `teensy_loader_cli`.
- Replace per-task RTT logging with USB serial logging (`teensy4-bsp` has a USB logger), prefixing each line with the task name.

**5. FPU registers are not saved on preemption (safety-critical).**
- The nRF52840 build uses software floating point (`thumbv7em-none-eabi`), and the context switch never saves the FPU registers (no `vpush` / `s16–s31` save in `arch/src/`).
- This flight code is mostly float math: fusion velocity and altitude, quaternions, filters.
- With hardware floating point (`thumbv7em-none-eabihf`), a task preempted mid-calculation could have its float registers overwritten by another task. That silently corrupts values like `fusionVel`, which decides apogee.
- Options:
  - **Quick:** build with software floating point. It's slower, but probably fast enough at 600 MHz. Measure it.
  - **Proper:** extend the context switch to save and restore `s16–s31` and handle lazy FPU stacking (EXC_RETURN bit 4). This is tricky assembly and needs stress testing.

**6. Config typo.** `.cargo/config.toml` targets `thumbv7em-none-eabih` (missing the `f`), so its `flip-link` linker setting never applies.

### Effort estimate

| # | Task | Experienced in embedded Rust | New to embedded Rust |
|---|---|---|---|
| 1 | Plain Rust blinky on Teensy with `teensy4-bsp` (no strangelove) | ½ day | 2–4 days |
| 2 | Board crate + `teensy41` platform feature | 1 day | 3–5 days |
| 3 | Clock speed fix | 1–2 hours | 1 day |
| 4 | Teensy flasher in `xtask` | 1 day | 2–3 days |
| 5 | USB serial logging | 1–2 days | 1 week |
| 6 | Embassy time driver | 2–4 days | 1–2 weeks |
| 7 | Get `two_tasks`, `preempt_task`, `mailbox_channel` running | 2–3 days | 1–2 weeks |
| 8 | FPU register saving *(optional)* | 1–2 weeks | Leave until much later |

Without step 8, using software floating point: about **2–3 weeks** if experienced, about **6–10 weeks** as a beginner.

| Item | Difficulty |
|---|---|
| Board crate / memory layout | Easy (reuse `imxrt-rt`) |
| Clock speed fix | Easy |
| Embassy time driver | Moderate, new code |
| USB flashing and logging | Moderate |
| **FPU register saving** | **Hard, and safety-critical** |
| Config typo | Trivial |

### Why the Teensy is harder than the nRF board

There's no debug probe. On the nRF52840 DK you can pause the chip, step through code and read memory. On the Teensy 4.1 you only have printing over USB, and a crash before USB starts shows nothing. Bugs in the time driver and context switch are much harder to find that way.

**Tip:** buy an nRF52840 DK (~$50) and learn strangelove on it first, where everything works and you have a debugger. Then port to the Teensy.

### Suggested order

1. Get an nRF52840 DK, run the three examples, and read `executor/` and `arch/`.
2. Get a plain Teensy 4.1 blinky working in Rust (`teensy4-bsp`).
3. Port strangelove to the Teensy (steps 2–7 above) using software floating point.
4. In parallel, build the runtime-independent `flight-logic` crate (Part 3, Phase 1).
5. Combine them, bench-test, then fly as a passenger next to a commercial altimeter.
6. Consider FPU register saving (step 8) only if software floating point is too slow.
7. Optionally contribute the Teensy port back to strangelove.

### Alternative: Embassy or RTIC directly

If the port stalls or strangelove changes too much, you can build on Embassy or RTIC directly, which keeps most of the benefits:
- Embassy's `InterruptExecutor` gives real preemption by interrupt priority: flight logic in a high-priority executor, SD/GPS/radio in the normal one.
- `embassy-sync` channels are the same primitives strangelove's mailboxes are built on.
- Copy strangelove's patterns on top: validated message types, explicit sends/receives per task, a mock board for host tests, and hardware-in-the-loop CI.

Keeping the flight logic in a runtime-independent `no_std` crate makes switching between these options cheap.

### References

- [teensy4-bsp](https://docs.rs/teensy4-bsp/)
- [teensy_strawman_rust: Teensy 4.1 bare-metal Rust with RTIC](https://awesome.ecosyste.ms/projects/github.com%2Fabitofhelp%2Fteensy_strawman_rust)
- [Example Embassy time driver (VA416xx)](https://egit.irs.uni-stuttgart.de/rust/va416xx-rs/raw/commit/43da650d7825fff0f222d62a941006cfa9b8944e/va416xx-embassy/src/lib.rs)
