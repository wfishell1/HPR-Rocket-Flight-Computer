# Rotation.ino → `rotation.rs`

Source: `Main Code/Rotation.ino` (572 lines) · Depends on: `Speed_Trig.ino` · Rust target: `rust/flight/src/rotation.rs`
Related: `ISSUES.md` §1–2, `TRIG_ROTATION_SD_TELEMETRY_PLAN.md` §4.2

---

## 1. Summary

`Rotation.ino` works out which way the rocket is pointing, using only the gyro. After liftoff the main loop adds up gyro readings, and every 10 ms (100 Hz) passes the total to one of two estimators. The default is an accurate **quaternion** method (`getQuatRotn`). The other is a cheaper **2D "DCM"** method (`getDCM2DRotn`), used only when canards are enabled. Both produce pitch, yaw, roll and **off-vertical**, the tilt away from straight up.

Off-vertical drives one safety flag, **`rotnOK`**. Event logic checks it before lighting a sustainer or airstart motor: it won't light a motor if the rocket has tilted past `maxAngle`, and it locks out staging for good past 45°. The angles also go to the SD log and the radio. The rest of the file is experimental or unused:
- `setCanards()`: active fin stabilization
- `setRTB()`: steering back to the launch point under drogue
- `magRotn()`: magnetometer orientation, never called
- `calcGPSdist()`: helper for `setRTB()`

For the Rust port, only the quaternion path, the `rotnOK` logic and the launch-angle seed are flight-critical.

---

## 2. Background you need to read the code

### Units (the main source of confusion)
| Quantity | Unit in the code | Example |
|---|---|---|
| `dx, dy, dz` (input) | gyro counts × microseconds. Multiply by `gyroGain` to get **millionths of a degree** | 1 s at 100 °/s with gain 0.07 → 1,428,571 × 1e6 ⇒ 100° |
| `gyroGain` (`gyro.gainZ`) | degrees/second per count | LSM6DSOX at 2000 dps = 0.07 |
| `pitchX`, `yawY`, `offVert` | **tenths of a degree** (int) | 450 = 45.0° |
| `rollZ` | **whole degrees** (long), unwrapped (can exceed 360) | 725 = 2 turns + 5° |
| `settings.maxAngle` | tenths of a degree (SD parse does `×10`) | 200 = 20° |
| `Speed_Trig` functions | take and return tenths of a degree | `speedArcTan(1.0) = 450` |

### Axes
- **Z** is the rocket's long axis (nose up on the pad), so a Z rotation is **roll**.
- **X** rotation is called `pitchX`; **Y** rotation is called `yawY`.
- Off-vertical is the angle between the rocket's Z axis and straight up. It combines pitch and yaw; roll doesn't change it.

### Why add up gyro readings first (main `.ino:1199-1212`)
```cpp
dx += gyro.x * fltTime.dt;   // every loop: counts × µs
...
else if (timeCurrent - lastRotn > rotnRate) {   // every 10 ms
    getQuatRotn(dx, dy, dz, gyro.gainZ);
    dx = dy = dz = 0;
}
```
Adding readings every loop is cheap integer maths. The more expensive orientation update then runs at 100 Hz on the total angle turned since the last update.

### Where the starting angle comes from (main `.ino:931-940`)
On the pad the accelerometer measures gravity, so `asin(accel.x / g)` gives the rail tilt. That gives `pitchX0` / `yawY0` in degrees. Setup then calls `getQuatRotn(pitchX0·1e6/gain, yawY0·1e6/gain, 0, gain)` once: one large fake gyro step that turns the quaternion to the rail angle.

---

## 3. Section by section

### 3.1 `getQuatRotn(dx, dy, dz, gyroGain)` (lines 14-128). Flight-critical

**Purpose:** track orientation as a quaternion `Quat = (a, b, c, d)` and output pitch, yaw, roll, off-vertical and `rotnOK`.

**State:** `static Quat` (starts at `(1,0,0,0)` = upright), plus `prevRollZ`, `quatRollZ`, `fullRollZ` for counting roll turns. Teensy 4 (`__IMXRT1062__`) uses `double`; older boards use `float`.

**Steps:**
1. **Convert to radians** (`:54-57`): `dx *= gyroGain · DEG_TO_RAD / 1e6`. dx/dy/dz are now small angle steps in radians.
2. **Quaternion derivative** (`:60-63`): `q̇ = ½ · q ⊗ (0, dx, dy, dz)`. This is the standard update for body-frame rotation rates.
3. **Update** (`:66-69`): `q += q̇`. A first-order step, accurate because each step is small (10 ms).
4. **Renormalize** (`:72-76`): divide by the length so `q` stays a unit quaternion (a valid rotation).
5. **Rotation matrix** (`:79-101`): build only the 5 of 9 entries needed. `Rotn3 = [R31, R32, R33]` is the bottom row; `R33 = a²−b²−c²+d²` is the cosine of the tilt.
6. **Euler angles** (`:104-107`):
   - `pitchX = atan2(R32, R33)`
   - `yawY = asin(−R31)`
   - both via `Speed_Trig`, in tenths of a degree
7. **Roll with turn counting** (`:109-113`):
   - `quatRollZ = atan2(R21, R11)` is in −180…180°.
   - A jump of more than 180° between updates means it wrapped, so `fullRollZ` goes up or down by one.
   - `rollZ = fullRollZ·360 + quatRollZ/10` (whole degrees).
8. **Off-vertical** (`:116-120`): `offVert = atan(√(tan²yaw + tan²pitch))`. ⚠ Only right for small angles (Issue R1).
9. **Safety flags** (`:123-126`):
   - `rotnOK = !rotationFault && offVert < maxAngle` (recomputed every update, so it can come back to true)
   - `if offVert > 450 → rotationFault = true` (latched for the rest of the flight, so `rotnOK` stays false)

**Called from:** setup `:938` (seed), main loop `:1210` (100 Hz, when canards are off).

### 3.2 `getDCM2DRotn(dx, dy, dz, gyroGain)` (lines 130-179). Only used with canards

**Purpose:** a cheaper estimator that treats the flight as a mostly 2D arc. The author measured 2–3° maximum difference from the quaternion method. It only runs when `stableRotn || stableVert`.

**State:** `static rawX, rawY, rawZ` (running angle totals in counts·µs), plus globals `cosZ`/`sinZ` (cos/sin of the roll angle, shared with `setCanards`).

**Steps:**
1. **Roll** (`:144-153`): `rawZ += dz`. Turn the new roll step into radians, then update `cosZ/sinZ` with the angle-addition formula, using the fast small-angle `sinSmallAngle`/`cosSmallAngle`.
2. **Pitch and yaw into the launch frame** (`:156-157`): `rawX += cosZ·dx − sinZ·dy`, `rawY += cosZ·dy + sinZ·dx`. The rocket's x/y gyro readings are rotated by the current roll back into the launch frame before being added up. Without this, a spinning rocket would mix pitch and yaw.
3. **Outputs** (`:160-162`): `rollZ` in degrees, `pitchX`/`yawY` in tenths, all directly from the totals.
4. **Off-vertical** (`:165-171`): the same small-angle formula as 3.1 ⚠.
5. **Safety flags** (`:174-177`):
   - Only before apogee (or in test mode).
   - Above `maxAngle`: `rotnOK = false`. It is **never set back to true** (Issue R3).
   - Above 450: `rotationFault` latches.

**Called from:** setup `:940` (seed), main loop `:1205` (every loop).

### 3.3 `setCanards()` (lines 181-377). Experimental, deferred

**Purpose:** PID control that moves 4 servo fins to hold roll at 0 and pitch/yaw at 0 (vertical). It runs between booster burnout and apogee, rate-limited by `controlInterval` (main `.ino:1218-1225`).

**Steps:**
1. **Errors:**
   - `rollError = rollZ % 360`
   - `pitchError = pitchX/10`
   - `yawError = yawY/10`
2. **Fin authority:**
   - Air density from baro pressure and temperature.
   - Fin drag `= ½·Cd·v²·A·ρ`, using `fusionVel` (100 m/s in test mode).
3. **Roll loop** (`stableRotn`):
   - `torque = Kp·err + Ki·∫err + Kd·gyro.z`, clamped to ±4.
   - Split across 4 fins.
   - `sin(throw) = torque / (arm · drag)`.
4. **Pitch/yaw loop** (`stableVert`, only when \|rollError\| < 30°):
   - Same PID.
   - The rate term is rotated by roll (`cosZ/sinZ`).
   - Torque goes to fins 1/2 (yaw) and 3/4 (pitch).
5. **Combine:**
   - `sin(throw)` = roll part ± pitch/yaw part, clamped to sin 45°.
   - `servo = 90° + asin(...)`.
   - All fins centered after apogee.
6. **Write** each servo, minus its trim. Prints `Serial` debug output in test mode.

### 3.4 `setRTB()` (lines 379-518). Experimental, unfinished

**Purpose:** "return to base." After apogee fire and before main deploy, roll the rocket to face the launch point, then use the fins to drift toward it.

**Steps:**
1. Drag model, same as canards.
2. **Bearing to launch point** using a great-circle formula through `Speed_Trig`, then subtract the magnetometer heading `atan2(mag.y, mag.x)` → `bearingError`.
3. **Fins 3/4:** roll PID toward the bearing, servo direction reversed (descending).
4. **Fins 1/2:** proportional to a "landing point error" from GPS distance and ground speed. The author's own comment block says the prediction model still needs to be designed.
5. Centers the fins after main deploy.

### 3.5 `calcGPSdist(Alon, Alat, Blon, Blat)` (lines 520-534)

A flat-earth distance between two GPS points:
- latitude difference × 111,111 m/°
- longitude difference × 111,111 · cos(lat) m/°
- then Pythagoras

Accurate enough over a few km. Only used by `setRTB`.

### 3.6 `magRotn()` (lines 536-573). Unused

Meant to give roll and tilt from the magnetometer:
- **Roll:** angle between the starting and current horizontal (x, y) magnetic vector.
- **Off-vertical:** angle between the magnetic vector and its horizontal part.
- **Pitch and yaw:** off-vertical split by `cos(roll)` and `sin(roll)`.

Nothing calls it, and its outputs (`magRoll`, `magOffVert`, `magPitch`, `magYaw`) are never read.

---

## 4. Issues in the current C++

Ranked by how much they matter. **P0** in-flight behavior · **P1** wrong but rarely hit, or blocks correct wiring · **P2** precision / robustness · **P3** experimental or dead code.

### Flight-critical (quaternion path + `rotnOK`)

| # | Pri | Where | Issue | Rust fix |
|---|---|---|---|---|
| R1 | **P0** | `:116-120`, `:166-171` | **Off-vertical reads low.** `atan(√(tan²yaw+tan²pitch))` is only right for small angles; the exact tilt is `acos(R33) = acos(cos pitch·cos yaw)`. At 35°/35° it reports **44.7°**, but the truth is **47.9°**, so the 45° lockout doesn't trip and `maxAngle` inhibits late. Error: 0.8° at 20°/20°, 2.2° at 30°/30°. | `off_vert = acos(R33)`. Needs team sign-off |
| R2 | **P0** | `Infilght_Recover.ino` | **Rotation state lost on a mid-flight reboot.** The quaternion restarts upright, `rotationFault` is cleared and `rotnOK = true`, so a reboot during boost could allow staging while tilted. | Save quaternion + fault state for recovery (with Sukrit), or block staging after a reboot |
| R3 | **P0** | `:124-126` vs `:174-177` | **The two methods disagree on `rotnOK`.** Quaternion: recomputed every update (can come back). DCM: only ever cleared, and only checked before apogee. The answer depends on whether canards are on. | One shared `RotationGuard` for both |
| R4 | P1 | `Infilght_Recover.ino:378` | **Unit mix-up.** Positive pitch uses `asin()` (radians); the other cases use `speedArcSin()` (tenths). The `> 200` check therefore never catches positive pitch, and has no `abs()` for negatives. | Not in `rotation.rs`, but log it for the in-flight recovery port |
| R5 | P1 | `declarations.h:268` | `maxAngle = 45` default is in degrees, but used as tenths (4.5°) if settings never load. | Default `max_angle = 450` (tenths) |
| R6 | P2 | main `:1199-1201` | `dx/dy/dz` are 32-bit: full-scale rate (~28.6k counts) × a loop stall ≥ ~75 ms (slow SD write) overflows. | `i64` accumulators |
| R7 | P2 | `:109-113` | Roll turn counting assumes < 180° per 10 ms update; above ~50 rev/s it miscounts silently. | Keep, document the limit, `debug_assert!` |
| R8 | P2 | main `:938` | The starting angle is seeded with one large first-order step, which loses accuracy at steep rail angles (> ~15°). | Build the quaternion directly from pitch0/yaw0 |
| R9 | P2 | `:72` | The `double` path renormalizes with `powf` (float precision). | Use `f64::sqrt` |
| R10 | P3 | `:104-107` | `Speed_Trig` truncates to 0.1° (always rounds down), so `offVert` is biased up to 0.1° low. | Optional: round, or compute with `libm` and convert |
| R11 | P3 | design | Gyro only: no correction from the accelerometer or magnetometer, so gyro bias drift adds up over the flight. Fine for the ~30 s that matter for staging. | Document it |

### DCM path

| # | Pri | Where | Issue | Rust fix |
|---|---|---|---|---|
| R12 | P2 | `:137-157` | `rawX/rawY/rawZ` are `float` totals of counts·µs. At large angles (~6e8 at 45°) the float resolution is ~64, so each small step loses precision and errors build up. | Use `i64` or `f64` totals |
| R13 | P2 | `:150-153` | `cosZ/sinZ` are updated by repeated angle addition and never renormalized, so `cos²+sin²` drifts away from 1. | Renormalize each step, or recompute from `rawZ` |

### Experimental / dead code (defer; record so nobody ports them as-is)

| # | Pri | Where | Issue |
|---|---|---|---|
| R14 | P3 | `:296-297` | Canards: the pitch/yaw torque clamp uses the sign of **`rollTorqueInput`**, so the clamped pitch/yaw correction can point the wrong way. |
| R15 | P3 | `:224` | Canards: `rollError = rollZ % 360` isn't wrapped to ±180, so a roll of 350° gives a +350° error instead of −10°. |
| R16 | P3 | `:197`, `:394` | Canards/RTB: `static lastUpdate = 0`, so the first `cdt` is the whole time since boot, which makes a huge jump in the integral term. |
| R17 | P3 | `:426-431` | RTB: passes float **degrees** to `speedSin/Cos`, which expect int **tenths**, so the bearing is wrong. The magnetometer heading is also in tenths, so the units don't match. |
| R18 | P3 | `:497-499` | RTB: `landPointEst = distance / speed` is a time, then `landPointError = distance − time`, which makes no sense. |
| R19 | P3 | `:491-506` | RTB: "zero fins 1/2 if bearing error > 20°" is overwritten right after. Also `0` is full deflection (90 is center). |
| R20 | P3 | `:536-573` | `magRotn`: loop bound `< 3600` should be `< -3600`; it uses the broken `speedArcCos` (inverted); roll has no direction; divide-by-zero on a zero vector. Its "off-vertical" is really the magnetic dip angle, not the rocket's tilt. Nothing calls it. |
| R21 | P3 | `:349-377` | `Serial` output inside the control loop. |

---

## 5. Rust translation plan

### What to translate
| C++ | Rust | Status |
|---|---|---|
| `getQuatRotn` | `QuatRotation` | **Translate now** (with R1, R3, R6, R8, R9 fixed) |
| `rotnOK` / `rotationFault` | `RotationGuard` | **Translate now** (shared, R3) |
| `getDCM2DRotn` | `Dcm2dRotation` | After quaternion (with R12, R13 fixed); only needed with canards |
| `calcGPSdist` | `calc_gps_dist()` | Small, pure, translate now |
| `setCanards`, `setRTB` | none | **Defer** (needs servo driver + redesign; R14–R19) |
| `magRotn` | none | **Leave out** (dead, R20) |

### Shape (follows the `event_logic.rs` flow: struct owns state, typed input/output, no globals)
```rust
pub struct Tenths(pub i32);                       // tenths of a degree

pub struct RotationInput {
    pub dx: i64, pub dy: i64, pub dz: i64,        // Σ gyro counts × dt_us since last update (R6)
    pub gyro_gain: f64,                           // °/s per count, from drivers::lsm6dsox
}

pub struct RotationOutput {
    pub pitch_x: Tenths, pub yaw_y: Tenths, pub off_vert: Tenths,
    pub roll_z_deg: i32,
    pub rotn_ok: bool, pub fault: bool,
}

pub struct RotationGuard { fault: bool }          // one rule for both methods (R3)
impl RotationGuard {
    fn update(&mut self, off_vert: Tenths, max_angle: Tenths) -> (bool /*rotn_ok*/, bool /*fault*/);
}

pub struct QuatRotation { q: [f64; 4], prev_roll: i32, full_roll: i32, guard: RotationGuard }
impl QuatRotation {
    pub fn new(pitch0_deg: f64, yaw0_deg: f64) -> Self;          // build q directly (R8)
    pub fn update(&mut self, inp: &RotationInput, s: &Settings) -> RotationOutput;
}
```

### What it needs from elsewhere
| Need | From |
|---|---|
| Oriented, bias-corrected gyro counts | Sukrit's `orient.rs` |
| `dt_us` | Sukrit's `flight_clock.rs` |
| `gyro_gain` | Matt's `lsm6dsox` scale constants |
| `max_angle`, `stable_rotn`, `stable_vert` | Add to `Settings` (`ISSUES.md` §1) |
| Call order: liftoff → rotation → `check_events()` | `main.rs` (`ISSUES.md` §1) |
| Starting accel at rest for `new()` | Calibration / setup (not ported yet) |

### Tests
1. **Unit:**
   - 90° about X only → `pitch_x = 900`, `off_vert = 900`.
   - Constant roll spin → `roll_z` counts past 360 correctly.
   - Known pitch/yaw pairs → `off_vert` matches `acos(cos p·cos y)` within 0.1°.
   - `RotationGuard`: comes back below `max_angle`, latches at 450.
   - Overflow: max rate × 100 ms doesn't wrap.
2. **Harness parity:** run the real `Rotation.ino` in `harness.cpp` on the CSV `gyro_*_dps` columns. Compare Rust row by row against a `--fixed` C++ build (with R1/R3 applied). Separately report where original and fixed differ, as evidence for the PR.
3. **Event-logic integration:** feed the Rust `rotn_ok` into `check_events()` and confirm the replay still matches. Add a tilted-flight case that produces `NoFireRotnLimit`.
