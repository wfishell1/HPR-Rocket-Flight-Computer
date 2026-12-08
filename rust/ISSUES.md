# Rust Translation: Open Issues

Places where the Rust translation is missing something or doesn't yet match the C++. Fix these later.
Priority: **P0** in-flight behavior · **P1** blocks correct wiring/tests · **P2** fidelity/hardware readiness · **P3** cleanup/deferred.
Related: `TRIG_ROTATION_SD_TELEMETRY_PLAN.md`, `EVENT_LOGIC_TODO.md`, `PR1_REVIEW.md`.

---

## 1. `event_logic.rs` ↔ rotation

The decision logic itself is correct: `fire_decision()` reads `rotn_ok` at the same point as `Event_Logic.ino:94-106`. The gaps are in the surrounding wiring.

- [ ] **P1. `rotn_ok` defaults to `false`.** `SensorInputs::default()` gives false; the C++ `rotnOK` starts true (`declarations.h:507`). If `main.rs` never writes it, every staging decision becomes `NoFireRotnLimit`.
  - Fix: write `inputs.rotn_ok` every tick from the rotation output. Keep the default false (it fails safe). Add a test that catches a missing write.
- [ ] **P1. `Settings` has no rotation fields.**
  - Add `max_angle` (tenths of a degree, default 450, capped at 450 like main `.ino:411`), `stable_rotn`, `stable_vert`, `fly_back`.
  - Note: the C++ default `maxAngle = 45` (`declarations.h:268`) is in the wrong units; don't copy it.
- [ ] **P2. No rule for rotation state on a false-liftoff reset.** The C++ reset (`Event_Logic.ino:31-63`) does not clear the quaternion, `rotationFault` or `dx/dy/dz`.
  - Fix: on `TickOutput.reset`, `main.rs` clears the gyro accumulators and keeps the quaternion.
  - Document everything `reset` means: accel integrator, high-g filter, radio counters/timer, SD sync, gyro accumulators.
- [ ] **P2. Tick order.** The C++ detects liftoff (main `.ino:1105`) *before* that tick's rotation runs (`:1199`). Rust detects liftoff inside `check_events()`.
  - Fix: order each tick as liftoff check → rotation update (sets `rotn_ok`) → `check_events()`. Otherwise the liftoff tick's gyro sample is dropped.
- [ ] **P2. No post-flight code.** The C++ sets `postFlightCode` 1–4 next to the inhibit events (used for beep codes). `TickOutput` doesn't carry it.
  - Fix: derive it from `RadioEvent` (`NoFireAltLimit`→2, `NoFireRotnLimit`→3, `NoFireRotnAltLimit`→4, fired→1), or add it to `TickOutput`. Also listed in `EVENT_LOGIC_TODO.md` §4.
- [ ] **P2. Nothing tests the rotation path.** The sims fly near-vertical and the harness fakes `rotnOK` from OpenRocket (`harness.cpp:383-386`), so `NoFireRotn*` never shows up in a replay.
  - Unit tests: `rotn_ok=false` at sustainer fire → `NoFireRotnLimit`, no pyro, `fire_check_time` set, no retry. Same for airstart 1 and 2, and for both flags false.
  - Fill in the empty stubs `liftoff_detected_above_g_trigger` and `check_flight_profile_and_stage_state_eq`.
  - Later: a tilted-flight sim replay.
- [ ] **P3. No canard / return-to-base hook (deferred).** Canards need "booster burnout has happened". `Phase >= BurnoutCheck` isn't exact during the false-liftoff window (PR #1 item 1).

### Target tick in `main.rs`
```rust
gyro_acc.add(oriented_gyro, dt_us);                         // i64 accumulators
if flight.flight_phase != Phase::Pad && rot_timer.due(now) {
    let r = quat.update(gyro_acc.take(), gyro_gain, &settings);
    inputs.rotn_ok = r.rotn_ok;                             // also feed r into the SD row and radio state
}
let out = flight.check_events(&inputs);
if out.reset { gyro_acc.clear(); /* also accel integrator, filter, radio */ }
```

---

## 2. `Rotation.ino` issues to carry into `rotation.rs`

Problems in the original C++ that the Rust version should fix, not copy. Each fix needs proof (see plan §2).

- [ ] **P0. Off-vertical reads low.** `atan(√(tan²yaw + tan²pitch))` (`Rotation.ino:116-120`, `:166-171`) is only right for small angles. At pitch = yaw = 35° it reports 44.7° when the true tilt is 47.9°, so the 45° lockout doesn't trip.
  - Fix: `acos(R33)` for the quaternion; `acos(cos pitch · cos yaw)` for DCM.
  - **Needs team sign-off.**
- [ ] **P0. Rotation state lost on a mid-flight reboot.** `Infilght_Recover.ino` never re-seeds the quaternion or restores `rotationFault`. After a reset the rocket reads as vertical with `rotnOK = true`.
  - Coordinate with Sukrit (reboot recovery).
- [ ] **P0. The two methods disagree on `rotnOK`.** The quaternion recomputes it every update; DCM only ever clears it and stops checking after apogee (`:174-177`).
  - Fix: one shared `RotationGuard` used by both.
  - Team call on the apogee gate.
- [ ] **P1. Unit mix-up in the launch-angle check.** `Infilght_Recover.ino:378` uses `asin()` (radians) for positive pitch; the other cases use `speedArcSin()` (tenths of a degree). The `> 200` check ignores positive pitch and has no `abs()`.
- [ ] **P2. `dx/dy/dz` can overflow.** They are i32 and overflow after a ≥ ~75 ms loop stall at full-scale rate. Use `i64`.
- [ ] **P2. Roll unwrap miscounts at high spin.** It assumes < 180° of roll per 10 ms update (`:111-113`), so it miscounts above ~50 rev/s. Add a `debug_assert!` and document the limit.
- [ ] **P2. Launch-angle seed is approximate.** It's one large integration step (main `.ino:938`), which loses accuracy at steep rail angles. Build the quaternion directly from pitch0/yaw0.
- [ ] **P3. Gyro only.** No accelerometer or magnetometer correction, so bias drift adds up. Document it.
- [ ] **P3. `magRotn()` is dead code with broken math.** Wrong loop bound `< 3600`, broken `speedArcCos`, roll has no direction. Leave it out, or port it fixed later (needs `lis3mdl`).
- [ ] **P3. Canards / return-to-base (`setCanards`, `setRTB`).** Defer.

---

## 3. Harness / testing

- [ ] Run the real `Speed_Trig.ino` + `Rotation.ino` in `harness.cpp` (stub `Servo`/`canard*`), fed from the CSV `gyro_*_dps` columns. Trace `pitchX,yawY,rollZ,offVert,rotnOK`.
- [ ] Add a `--fixed` harness flag (`#ifdef HARNESS_FIXED`) so Rust fixes can be checked against a fixed C++ build, plus a test listing where original and fixed differ.

---

## 4. Translation progress log

Add an entry here whenever a translation is left incomplete.

| Date | File | What's missing | Pri |
|---|---|---|---|
| 2026-11-14 | `event_logic.rs` | See §1 | P1–P3 |
| | `rotation.rs` | Not started; see §2 and plan §4.2 | |
