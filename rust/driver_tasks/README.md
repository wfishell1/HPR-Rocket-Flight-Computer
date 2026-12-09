# Driver tasks

The drivers in `rust/drivers` as strangelove tasks, running on the fake chips on a laptop.

    cargo test
    cargo run
    cargo run --release -- <flight.csv> <pyro_out.csv>

The last one flies an OpenRocket flight with a stand-in flight task (`demo_flight.rs`).
`OpenRocket/tools/fly_faults.py` uses it to compare hardware faults against the original C++.

Cargo fetches strangelove from GitHub at the commit pinned in `Cargo.toml` (no local clone
needed); to move to a newer strangelove, change `rev` there and rerun the tests. Also needs the
nightly in `rust-toolchain.toml` (rustup installs it). This is its own workspace, so the rest of
`rust/` still builds without either.

## Tasks

| Task | Owns | Sends | Receives |
|---|---|---|---|
| `i2c_sensors` | IMU, barometer, magnetometer | `I2C_EVENTS` | |
| `spi_devices` | high-G, radio | `SPI_EVENTS` | `RADIO_COMMANDS` |
| `gps` | GPS | `GPS_EVENTS` | `GPS_COMMANDS` |
| `pyro` | four pyro channels | `PYRO_STATUS` | `FIRE_COMMANDS` |
| `flight` | **placeholder** | all commands | all events |

One task per bus, because strangelove gives each hardware block to a single task. Messages are in
`messages.rs`, channels in `main.rs`, the simulated board in `board.rs`.

## Writing the flight task

- Fill in `flight.rs`, keeping its channels. Run `FlightComputer::tick` on a timer, not on sensor
  messages, so a dead sensor can't stop it.
- A part that doesn't answer sends `Fault(part)` at its sample rate until it recovers. What to do
  without that sensor is up to the flight code.
- Driver tasks never wait long for the flight task: if a channel stays full, the reading is dropped.
- Sending a command does wait while its channel is full. Use `send_or_drop` for telemetry.
- Send `Fire` once per charge. The pyro task ends the pulse itself (2 s at most).
- `board::advance` moves the chips and the task timers together. To fly an OpenRocket flight, also
  update `board::with(|b| b.world...)` from the samples, as `sim::driver_replay` does.

## Limits

- On a laptop strangelove doesn't restart a crashed task or interrupt a stuck one: a panic ends the
  run. The tasks are marked `Restart` and reopen their own hardware, but that needs a real board to
  run, and hasn't been tested.
- For the same reason, a GPS that never answers its configuration holds up every task for 4.5
  simulated seconds. Configure it on the pad.
- An IMU that loses its settings is noticed and set up again. Other sensors that answer with wrong data
  aren't detected.
- No SD task: `drivers::sd` is only an interface so far, and the log format lives in `flight`.
