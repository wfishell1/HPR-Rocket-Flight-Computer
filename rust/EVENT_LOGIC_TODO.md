# Event Logic Rust Port: TODO

Porting `Main Code/Event_Logic.ino` (`checkEvents()`) to `rust/src/event_logic.rs`.
Baseline to match: `OpenRocket/*_sensors_cpp_trace.csv` and `OpenRocket/*_sensors_cpp_events.csv`.

## 1. Get it compiling

- [ ] Move `#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]` back directly above `enum Phase` (it's currently attached to `const TestMode`)
- [ ] Remove module-level `const TestMode: bool;`, `let inflight_recovery`, and the bare assignments (not legal Rust)
- [ ] Add `log` to `[dependencies]` in `Cargo.toml` (or drop the `use log::...`)
- [ ] Derive `Clone, Copy` (and `Debug`) on `SensorInputs` so `Flight` can derive `Copy`
- [ ] In `Flight::new()`, initialise `sensor_history` with `[None; 2]` (currently a type, not a value)
- [ ] `update_current_info`:
  - [ ] Store `Some(*current_input)` instead of the reference
  - [ ] Don't `*` deref an `Option`
  - [ ] Fix fill order: `[0]` = current, `[1]` = previous (first sample currently lands in `[1]`)
- [ ] `timeout_check`: remove the stale `current_input` reference; unwrap `sensor_history[0]`
- [ ] `false_trigger`:
  - [ ] `Phase:BoostUnconfirmed` → `Phase::BoostUnconfirmed`
  - [ ] `Settings.x` / `settings.x` → `self.settings.x`
  - [ ] Add the missing `{` after the `if` on line 108
  - [ ] Fix `accel_alt` (not `mut`, and not a field on `SensorInputs`)
- [ ] `booster_burnout`: remove dangling `self.` and the extra `}` (current parse error)

## 2. Settings (`settings.rs`)

- [ ] Add `test_mode: bool`
- [ ] Add `inflight_recover: u8` (0 / 1 / 2)
- [ ] Add `flt_profile` (S / 2 / A / B), ideally an enum
- [ ] Add `booster_separation_delay_us`, `sustainer_fire_delay_us`
- [ ] Add airstart settings (`air_start1_event`, `air_start1_delay`, `air_start2_event`, `air_start2_delay`)
- [ ] Add pyro function assignments (which pyro is apogee / main / booster / sustainer / airstart)
- [ ] Verify `threshold_alt_m = 61.0` against what the harness uses (C++ comments say 100 ft = 30.5 m)
- [ ] Remove the "THIS NEEDS TO BE UPDATED" comment: 200.0 m == `--main-ft 656.16`; just keep everything in meters

## 3. Logic fixes (will compile but behave wrong)

- [ ] **False-trigger reset scope bug:** the reset check must only run while in `BoostUnconfirmed` (it's inside `if (events.falseLiftoffCheck)` in C++). Right now it runs in every phase and would reset to `Pad` during coast/descent.
- [ ] Keep same-tick order: clear the false-liftoff check *then* still evaluate the reset condition in that same tick (matches C++)
- [ ] Make `accel_alt` an input in `SensorInputs` (C++ integrates it in `loop()`, not `checkEvents()`); delete the `time * vel + baro_alt` line
- [ ] Reset must signal the caller to clear `accelVel`/`accelAlt`, high-g filter, packet counters, radio timer, and `syncSD()` (return an action instead of only `*self = Flight::new(...)`)
- [ ] Decide flags vs `Phase`: `falseLiftoffCheck`, `boosterBurnout`, `boosterBurnoutCheck`, `apogee` can overlap in C++ (e.g. burnout during false-liftoff window on a short-burn motor). Pick `Phase` + side flags, or sub-states.
- [ ] Add Pad → BoostUnconfirmed liftoff detection (`accel.z > gTrigger`); lives in main `.ino` / harness.cpp:343, not `checkEvents()`

## 4. Supporting types

- [ ] Event-times struct (equivalent of `fltTime.*`): liftoff, boosterBurnout, boosterSeparation, sustainerFireCheck, sustainerIgnition, sustainerBurnout, airStart1/2 (check/fire/ignition/burnout), apogee, apogeeFire, apogeeSeparation, mainDeploy, touchdown
- [ ] Output/action type returned per tick: radio event code, pyro(s) to fire, sync SD, reset integrators, EEPROM `lastEvent` write
- [ ] Radio event enum, including profile `'B'` variants (`Booster_*`)
- [ ] Post-flight code enum (separate type from radio event, so the airstart swap bug can't compile)

## 5. Port `checkEvents()` blocks

Single-stage path first:

- [ ] Timeout (lines 13–25), GPS touchdown time deferred
- [ ] False liftoff check / reset (31–63)
- [ ] Booster burnout `accel.z <= 0` (66–71), record burnout time
- [ ] Burnout burp window: revert if `accel.z > 0` within `boosterBurpTime` and not test mode (74–79)
- [ ] Apogee detection: accel (`accelVel < -10`) OR baro (`baro.Vel < -10 && accelVel < 70 && alt+base < 9000`) OR fusion (`fusionVel < 0`) (261–272)
- [ ] Apogee fire after `apogee_delay` (275–281)
- [ ] SD sync 3 s after apogee fire (284)
- [ ] Separation detect: `accel.z > 4g` within 2 s of apogee fire (287–292)
- [ ] Main deploy: `baro.Alt < mainDeployAlt` and ≥1 s after apogee fire (295–301)
- [ ] Under-chute detect: 50 ms–3 s after main and `accelNow > 50` (304–307)
- [ ] SD sync 3 s after main (310)
- [ ] Pyro turn-off after `fireTime` (+ pseudo-PWM hook) (313–321)
- [ ] Touchdown: `baroTouchdown > trigger && baro.Alt < 46`, not test mode, no pyro firing (324–335)

Then multi-stage:

- [ ] 2-stage: booster separation, sustainer fire w/ alt/rotn inhibit + post-flight codes, sustainer ignition, sustainer burnout (82–121)
- [ ] Airstart 1/2: fire on ignition or burnout event, inhibit checks, ignition, burnout with burp check (124–258); fix the swapped `postFlightCode`/`radio.event` at lines 143–144

## 6. Replay testing

- [ ] Test that reads `Single_Stage_High_Powered_Rocket_Test_sensors_cpp_trace.csv` into `SensorInputs` (`accel_z_counts`, `accelNow`, `accelVel`, `accelAlt`, `fusionVel`, `baro_Alt`, `baro_Vel`, `baroTouchdown`, `altOK`, `rotnOK`)
- [ ] Compare emitted events to `_cpp_events.csv`; expected: liftoff 2.079 s, burnout 3.844 s, apogee fire 9.847 s, mains 36.72 s
- [ ] Same for `2_Stage_High_Powered_Rocket_Test_sensors_cpp_*.csv` once 2-stage is ported
- [ ] Unit test for the false-trigger reset (ensure it can't fire outside `BoostUnconfirmed`)

## 7. After parity: new stuff

- [ ] GPS touchdown/timeout time (separate struct)
- [ ] Hook `Flight` outputs to real I/O (pyro pins, SD, radio, EEPROM)
