# Generic Stage Logic: Plan

Goal: replace the copy-pasted 2-stage / airstart blocks in `Event_Logic.ino` (lines 81–258)
with one set of generic motor checks that every flight profile reuses.

## What stays as-is

`event_logic.rs` through line 219 (end of `fire_pyros`) is generic and runs for every profile:

| Rust | `.ino` |
|---|---|
| `pyro_global`, `fire_pyros` | `pyroFire`, `firePyros()` |
| `timeout_check` | 12–25 |
| `liftoff_check` | main `.ino` 1104 |
| `update_current_info` | `loop()` integration |
| `false_trigger` | 31–63 |
| `booster_burnout` | 66–71 |
| `booster_motor_burp` | 74–79 |

Everything from line 220 on (the `two_stage_*` functions) gets rewritten using the plan below.

## Fix first (blocks compiling)

- [ ] `StageStage` → `StageState` (field type on line 95 and `new()` line 110)
- [ ] `#[derive(Debug, Clone, Copy, Default, PartialEq)]` on `MotorStage`
- [ ] `#[derive(Debug, Clone, Copy, PartialEq)]` on `StageState` (`Flight` derives `Copy`)
- [ ] `#[derive(Debug, Clone, Copy, PartialEq)]` on `AirstartConfig` (`FlightProfile` derives them)
- [ ] `stages` should be private (`StageState` is private, so a `pub` field of it won't compile)
- [ ] `Flight::new`: delete the four old `sustainer_*` / `booster_separation_time` lines (119–122)
- [ ] `Flight::new`: build `stages` from `settings.flight_profile` instead of hardcoding `Single`
- [ ] `TryFrom<char> for AirstartTrigger` (`'I'` → `Ignition`, `'B'` → `Burnout`) for settings parsing

## The pattern

Every upper-stage motor (sustainer, airstart 1, airstart 2) goes through the same four steps.
Only step 1 differs per motor.

```
1. trigger        is it time to try?                       (per motor, one condition)
2. fire_decision  alt_ok && rotn_ok -> fire, else NoFire   (generic)
3. ignition       accel_now > 10                           (generic)
4. burnout        accel_now < 0 (+ burp window for airstart) (generic)
```

2-stage also has **separation** before the sustainer. That is the only profile-specific step.

## Data

```
Settings.flight_profile (config, never changes)
    Single
    Booster
    TwoStage { booster_separation_delay_us, sustainer_fire_delay_us }
    AirStart { booster_separation_delay_us, airstart1: AirstartConfig, airstart2: AirstartConfig }
        AirstartConfig { trigger: Ignition | Burnout, delay_us }

Flight.stages (runtime, built in Flight::new from flight_profile, reset by false trigger)
    Single
    Booster
    TwoStage { booster_separation_time, sustainer: MotorStage }
    AirStart { airstart1: MotorStage, airstart2: MotorStage }

MotorStage (one motor's event times, all start None)
    fire_check_time      decision made (fired or inhibited), the one-shot guard
    fire_time            pyro actually fired
    ignition_time        motor lit
    burnout_check_time   airstart burp window started
    burnout_time         motor burned out

Flight.burnout_time stays on Flight: booster burnout is used by every profile.
```

## Generic methods (on `MotorStage`)

These take the current `SensorInputs` and `Phase`. They don't touch pyros or settings.
"before apogee" everywhere means `phase < Phase::Apogee` (NOT `== Coast`: airstart can fire during `Boost`).

### fire_decision(sensors, fire_event) -> (Option<RadioEvent>, fire: bool)
Replaces `.ino` 93–105, 127–150, 152–174, 193–215, 218–240.
```
fire_check_time = Some(now)
if alt_ok && rotn_ok:
    fire_time = Some(now)
    return (fire_event, fire = true)
else if !rotn_ok && !alt_ok: return (NoFireRotnAltLimit, false)
else if !rotn_ok:            return (NoFireRotnLimit, false)
else:                        return (NoFireAltLimit, false)
```
The caller calls `self.fire_pyros(role)` when `fire == true`.

### ignition_check(sensors, phase, ignition_event) -> Option<RadioEvent>
Replaces `.ino` 108–112, 177–182, 243–248.
```
if before apogee && fire_time is Some && ignition_time is None && accel_now > 10.0:
    ignition_time = Some(now)
    return ignition_event
```

### burnout_check(sensors, phase, burnout_event, burp_window: Option<u32>) -> Option<RadioEvent>
Sustainer passes `None`, airstart passes `Some(settings.booster_burp_time_us())`.

Sustainer rule (`None`), `.ino` 115–119:
```
if before apogee && ignition_time is Some(ign) && burnout_time is None
   && accel_now < 0.0 && now - ign > 100_000:
    burnout_time = Some(now)
    return burnout_event
```

Airstart rule (`Some(burp)`), `.ino` 185–191 / 251–258:
```
if ignition_time is Some && burnout_time is None:
    if burnout_check_time is None && before apogee && accel_now < 0.0:
        burnout_check_time = Some(now)                         // start burp window
    if burnout_check_time is Some(t):
        if now < t + burp && accel_z > 0:  burnout_check_time = None   // burp, motor still burning
        else if now > t + burp:
            burnout_check_time = None
            burnout_time = Some(t)                              // C++ keeps the window start time
            return burnout_event
```

## Triggers (per motor, written in `check_events`)

Every trigger also requires `motor.fire_check_time is None`.

| Motor | Trigger | `.ino` |
|---|---|---|
| Sustainer | before apogee (or test mode), `booster_separation_time` is Some(sep), no pyro firing, `now - sep > sustainer_fire_delay_us` | 93 |
| Airstart 1, `Ignition` | not `BoostUnconfirmed`, `now > airstart1.delay_us` (time since liftoff) | 127 |
| Airstart 1, `Burnout` | booster burned out (`phase >= BurnoutCheck`), `now > burnout_time + airstart1.delay_us` | 152 |
| Airstart 2, `Ignition` | before apogee, `airstart1.ignition_time` is Some(t), `now > t + airstart2.delay_us` | 193 |
| Airstart 2, `Burnout` | before apogee, `airstart1.burnout_time` is Some(t), `now > t + airstart2.delay_us` | 218 |

Airstart 1 and 2 `Ignition`/`Burnout` share one helper: "anchor time is Some and now > anchor + delay".

## Separation (2-stage only)

Keep `two_stage_flight_check_fire_seperation_charge`, but:
- remove its `if let FlightProfile::TwoStage` wrapper (the caller does that)
- take `booster_separation_delay_us` as a parameter
- read/write `booster_separation_time` inside `StageState::TwoStage`

## check_events() order (one tick)

```
generic start:  timeout, false trigger, booster burnout, booster burp      (.ino 12–79)

match (flight_profile, stages):
    TwoStage:                                                               (.ino 81–121)
        separation
        if sustainer trigger:
            (event, fire) = sustainer.fire_decision(...)
            if fire: fire_pyros(SustainerIgnition)
        sustainer.ignition_check(SustainerIgnition)
        sustainer.burnout_check(SustainerBurnout, None)
    AirStart:                                                               (.ino 123–258)
        airstart1: trigger -> fire_decision -> fire_pyros(Airstart1) -> ignition -> burnout(Some(burp))
        airstart2: same, with Airstart2 role/events     <- must run AFTER airstart1 (reads its times)
    Single | Booster:
        nothing

generic end:    apogee ... touchdown                                        (.ino 260–337, later)
pyro turn-off   (last, so pyro_global matches C++ timing)                   (.ino 313–321)

return the last event seen this tick (C++ radio.event: last write wins)
```

## Rust gotchas

- **Borrowing:** you can't hold `&mut self.stages` and call `self.fire_pyros()` at the same time.
  Copy the needed values out first (`MotorStage` is `Copy`), or let `fire_decision` return `fire: bool`
  and call `fire_pyros` after the `match` arm releases the borrow.
- **Underflow:** use `now.saturating_sub(t)` or `now > t + delay` instead of `now - t` when `t` might be larger.
- **One-shot:** every "fire" step must check `fire_check_time.is_none()` first, or it re-fires every tick.

## Delete when done

- `two_stage_flight_check_second_stage` → trigger in `check_events` + `MotorStage::fire_decision`
- `two_stage_flight_sustainer_ignition` → `MotorStage::ignition_check`
- `two_stage_flight_check_sustainer_burnout` → `MotorStage::burnout_check`

## Not covered here

- Generic end section (apogee → touchdown, `.ino` 260–337), written once for every profile
- Booster-profile event renaming helper (`Booster_*` events)
- `post_flight_code` (unused in C++, optional)
