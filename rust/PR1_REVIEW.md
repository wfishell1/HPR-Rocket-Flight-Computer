# PR #1 Review — Event Logic Rust Port

Review by **matthewlafrance** on 2026-10-30, status **CHANGES_REQUESTED**.
PR: https://github.com/wfishell1/HPR-Rocket-Flight-Computer/pull/1

> Nice work. Testing the Rust port against the real, unmodified `Event_Logic.ino`, row by row, is a great way to prove it's faithful, and the 2-stage replay matches the C++ event for event. A few things need fixing before merge.

Items are ordered by priority. Original review numbers are shown as (#N).

**Priority key**
- **P0:** changes how the flight computer behaves in flight. Fix before anything else.
- **P1:** blocks merging or breaks the build or tests.
- **P2:** needed for running on hardware, or for the traces to be trustworthy.
- **P3:** team or design question, not part of this PR.

---

## P0: Flight-behavior correctness

### 1. Burnout can't be detected during the false-liftoff window (#4)
**Where:** `rust/src/event_logic.rs:157-165`

- **C++:** burnout fires on `liftoff && accel.z <= 0`, so it can happen while `falseLiftoffCheck` is still true.
- **Rust:** burnout also requires `Phase::Boost`, so it waits until liftoff is confirmed.
- **Impact:** on a short burn, `burnout_time` comes out later than in the C++. That shifts the burp window and the separation delay.
- **Fix:** match the C++ condition, or add a short-burn sim showing it doesn't matter.
- [ ] Done

### 2. Counts per g is hard-coded as 2048, but the IMU gives 2049 (#5)
**Where:** `rust/src/settings.rs:58-59`

- The LSM6DSOX is 0.488 mg/count, so the original computes `g = 1/gain` = 2049.
- This value drives the **liftoff trigger**.
- **Fix:** Matthew will make the driver's scale constants public. Derive `counts_per_g` and `g_trigger_counts` from them instead of hard-coding.
- **Depends on:** the `matthew/drivers` scale constants. Matthew offered to help.
- [ ] Done

---

## P1: Merge blockers / build and test

### 3. `rust/Cargo.toml` breaks any other crate under `rust/` (#1)
- The root manifest is a package with an empty `[workspace]`.
- After merging with `matthew/drivers`, building `rust/drivers` fails with "current package believes it's in a workspace when it's not".
- **Fix:** make `rust/Cargo.toml` a workspace with no package of its own, and move this crate to `rust/flight/`:

```toml
[workspace]
members = ["drivers", "flight"]   # this crate moves to rust/flight/
resolver = "2"
```

- Matthew offered to help.
- [ ] Done

### 4. `replay_single_stage` test fails (#2)
- It reads `Single_Stage_..._cpp_trace.csv` and `..._cpp_events.csv`, which aren't committed. `cargo test` gives 3 passed, 1 failed.
- **Fix:** commit the fixtures. They exist locally but are untracked:
  - `OpenRocket/Single_Stage_High_Powered_Rocket_Test_sensors_cpp_trace.csv`
  - `OpenRocket/Single_Stage_High_Powered_Rocket_Test_sensors_cpp_events.csv`
- If item 6 (regenerating at 100 Hz) lands first, commit the regenerated versions instead.
- [ ] Done

---

## P2: Hardware readiness and trace fidelity

### 5. No `no_std` (#3)
- `lib.rs` needs `#![cfg_attr(not(test), no_std)]` to run on the Teensy.
- It already builds with it, so this is a one-line fix.
- [ ] Done

### 6. Traces use a 25 Hz barometer, but the real one runs at about 100 Hz (#6)
- The MS5611 gives about 100 Hz of pressure readings.
- Baro velocity (a 10-sample window) and touchdown (5 samples) behave differently at 25 Hz, so the traces don't match what the board will see.
- **Fix:** regenerate the traces with `--baro-hz 100`. Do this before committing the fixtures in item 4.
- [ ] Done

---

## P3: Team question (not for this PR)

### 7. Nothing produces `SensorInputs` yet (#7)
- `SensorInputs` holds derived values (`accel_now`, `accel_vel`, `fusion_vel`, `baro_alt`, `baro_vel`, `alt_ok`, `rotn_ok`, …).
- The drivers return raw chip-axis counts and pressure in pascals.
- The layer in between doesn't exist in Rust yet: orientation and bias, the IMU/high-G switch, integration, fusion, baro smoothing, and resetting on `TickOutput.reset`.
- The C++ harness already has this layer, so it can serve as the reference.
- **Action:** decide as a team who owns it.

---

## Suggested order of work
1. Item 6: regenerate traces at 100 Hz.
2. Item 4: commit the regenerated fixtures so `cargo test` passes.
3. Item 1: fix the burnout condition, using the passing replay tests to check it against the C++.
4. Item 5: add `no_std`.
5. Items 2 and 3: coordinate with Matthew on the workspace restructure and the driver scale constants.
6. Item 7: bring it up with the team.
