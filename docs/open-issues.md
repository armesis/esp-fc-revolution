# Open Issues & Technical Debt Register

Findings from the 2026-08-10 audit of the Wave 2 autonomy work. Each item has an
ID so commits and discussion can reference it (`fix(alt-hold): resolve A1 …`).

Status values: **open** · **in progress** · **resolved** · **wontfix**

---

## A — Control & estimation correctness

### A1 · Contradictory vertical-acceleration sign fixes — **open** · high
The last two commits on the branch fix the *same symptom* in two *different*
places, in a way that is very likely now double-corrected:

- `21540b8 fix(baro): flip az_world sign` changed
  `az_world = accelWorld.z - ACCEL_G` → `+ ACCEL_G` in `BaroSensor.cpp:129`.
- `dc9d151 fix(sim): flip IMU Z axis` then added `<pose>0 0 0 π 0 0</pose>` to the
  IMU sensor in `sim/model/model.sdf`, rotating the sensor frame 180° about X.

Two problems:

1. **The firmware change is wrong for real hardware.** With the standard
   specific-force convention (accel reads +1 g up at rest), `- ACCEL_G` is the
   correct gravity removal. The `+ ACCEL_G` version only makes sense against a
   simulator that reports −9.81 at rest — which is exactly what the *second*
   commit then arranged. A simulator convention has been baked into shared
   firmware. Violates principle 3 in `context.md`.
2. **Rotating the IMU π about X also flips gyro Y and Z.** `espfc_gz_bridge.cpp`
   passes `angular_velocity` through unmodified (lines 607–609), so pitch rate and
   yaw rate now reach the rate controller with inverted sign. That should
   destabilise attitude control in simulation, or be silently cancelled by some
   other sign error.

**Action:** pick one convention (recommend: standard specific force, `- ACCEL_G`
in firmware, no IMU pose rotation in the SDF), fix any axis mapping needed in the
*bridge*, and add a host test that asserts `vzEst ≈ 0` for a hovering aircraft and
`> 0` while climbing.

### A2 · Two competing altitude controllers — **open** · high
`Control/AltController` (cascaded, writes `setpoint.rate[AXIS_THRUST]` as
normalised throttle) and `MavlinkManager::updateTakeoffControl()`
(`MavlinkManager.cpp:444`, PI+D, writes synthetic RC channel values in µs) both
control altitude, on different signals (`altitudeFiltered` vs `altitude`), at
different rates, with independent integrators and no arbitration.

If `FC_ALT_EN` is set while a guided takeoff is running, the takeoff controller's
throttle enters as a stick input, which `altHoldLoop()` then reads as a *climb-rate
command* — and also overwrites the throttle the takeoff controller just set.

**Action:** delete the takeoff controller's control law. `MAV_CMD_NAV_TAKEOFF`
should set a target altitude on the one altitude controller and let a navigation
state machine own the sequencing.

### A3 · `MODE_ALTITUDE_HOLD` is declared but never used — **open** · medium
The flight mode exists in `ModelConfig.h:97` and takes a slot in the mode mask,
but nothing reads it. Altitude hold is actually gated by `baro.altHoldEnabled`,
which is only writable via MAVLink `PARAM_SET`. So the feature cannot be bound to
an AUX switch, cannot be entered from a real transmitter, and does not participate
in `Actuator`'s mode-activation and arming logic.

**Action:** wire the mode properly through `isModeActive(MODE_ALTITUDE_HOLD)` and
make the MAVLink param a *secondary* way to set the same flag.

### A4 · `AltController` outer loop is P-only with no feedforward — **open** · low
Acceptable for a first cut, but it means steady-state altitude error is rejected
only by the inner loop's integrator, which is also carrying the hover-throttle
trim. Expect slow settling. Revisit once A1/A2 are resolved and it can actually
be measured.

### A5 · `_dt` is captured once at `init()` — **open** · low
`AltController::init()` snapshots `1/loopTimer.rate`. The inner loop's D-term and
integrator use that fixed value rather than measured elapsed time. Fine while the
loop rate is stable; wrong if a tick is missed, and jitter goes straight into the
D-term. Prefer measured `dt` with a clamp.

### A6 · No `dt` guard on the vzEst complementary filter — **open** · low
`BaroSensor::updateAltitude()` derives `dt` from `baro.rate`, not from actual
elapsed time, and differentiates `altitudeFiltered` with it. Any baro read jitter
appears as velocity noise.

---

## S — Structure & layering

### S1 · Control state lives in `BaroState` — **open** · high
`ModelState.h:317–331` puts altitude-hold gains (`altKp`, `altKpVz`, `altKiVz`,
`altKdVz`), the enable/init flags, the target, and the `vzEst` estimator state
inside the *barometer sensor* struct. The stated reason in the design spec was
"so `MavlinkManager` can set them via `Model&` without needing a new reference" —
i.e. convenience, not design.

**Action:** introduce `AltitudeControlState` / `AltitudeEstimatorState` (or a
general `NavState`) and move these out. This is the enabling refactor for
everything in Phases 2–4: horizontal position control will need the same kind of
home, and it must not end up in `GpsState`.

### S2 · Estimation embedded in a sensor driver — **open** · medium
The `vzEst` complementary filter lives inside `BaroSensor::updateAltitude()`. It
consumes `accel.adc` and `attitude.quaternion` — data the baro driver has no
business knowing about — and runs at baro rate rather than the rate its
accelerometer term needs.

**Action:** extract an `AltitudeEstimator` that runs on the control tick,
consuming baro samples when they arrive and accel every tick.

### S3 · `hilMode` conflates "simulated sensors" with "SITL build" — **open** · medium
`hilMode` currently gates: sensor injection, RC source selection, failsafe
suppression, and about seven arming-disabled flags in `Actuator.cpp`. Real HITL on
ESP32 hardware needs sensor injection *without* blanket arming bypass.

**Action:** split into `sensorsExternal` (where sensor data comes from) and an
explicit, narrower `armingBypass` that is compiled out on non-SITL targets.

### S4 · Dead code from the pre-cascade alt hold — **open** · low
`ALT_PTERM_SCALE` / `ALT_ITERM_SCALE` / `ALT_DTERM_SCALE` in `Control/Pid.h`,
`outerPid[AXIS_THRUST]`, `config.pid[FC_PID_ALT]` and `baro.altHoldThrottle` are
no longer read by the flight path but are still reachable from MSP_SET_PID —
so a user tuning "altitude PID" in Betaflight Configurator silently changes
nothing. Either repoint MSP at the real gains or remove the slots.

---

## P — Parameters & configuration

### P1 · Three parallel parameter systems — **open** · high
1. `ModelConfig` — persisted to flash, exposed via CLI and MSP. The real one.
2. A hardcoded 19-entry table in `MavlinkManager.cpp` (`paramNameByIndex`,
   `PARAM_COUNT`), with a `switch` in three places that must be kept in sync.
3. Raw float fields on `BaroState`, set only by (2), persisted by nothing.

Consequences: alt-hold gains are **lost on reboot**, cannot be set from CLI or
Configurator, and adding a parameter means editing three switch statements and
bumping a count by hand.

**Action:** make MAVLink params a *view* over `ModelConfig` driven by a single
static descriptor table (name, type, offset, min, max, default).

### P2 · Alt-hold gains are not persisted — **open** · high
Direct consequence of P1, called out separately because it makes tuning sessions
non-reproducible: every SITL restart resets to compiled-in defaults.

---

## T — Testing & verification

### T1 · Zero test coverage of fork work — **open** · high
`test/` contains only upstream tests (`test_math`, `test_msp`, `test_esc`,
`test_fc`, `test_input_crsf`). Nothing covers the MAVLink parser/codec, the
altitude controller, or the vertical velocity estimator — despite a native
toolchain being available and the MAVLink roadmap listing "Phase 5 — Verification"
as the remaining gap since February.

**Minimum viable set:**
- MAVLink frame parse/CRC round-trip (fuzz a bit — it parses network input).
- `AltController`: step response, integrator anti-windup, output clamping, reset
  on disarm.
- Vertical velocity estimator: hover → 0, steady climb → +v, sign conventions.

### T2 · No regression harness for SITL — **open** · medium
Every claim of "alt hold works" in `sitl-notebook.md` is a manual observation.
There is no scripted scenario that arms, climbs to 5 m, holds for 60 s, and
asserts drift bounds. Without one, every controller change is a re-litigation.

### T3 · CI does not build SITL — **open** · medium
`.github/workflows/platformio.yml` builds embedded targets only. The CMake/SITL
path — the one all current development uses — is unverified in CI, as is the
Gazebo bridge.

---

## R — Repository hygiene

### R1 · Fork tooling scattered in repo root — **open** · low
`sitl_dashboard.py` (1158 lines), `joystick_monitor.py`, `motor_ui_server.py`,
`msp_motor_ui.py` sit next to `platformio.ini`. Move to `tools/`.

### R2 · `sim/# terminal 0: clean old processes.sh` — **open** · low
A filename containing `#` and spaces, which several shells and `make` will fight
over. Rename to `sim/clean.sh`.

### R3 · Duplicated Python MSP/motor UIs — **open** · low
`motor_ui_server.py` and `msp_motor_ui.py` are two implementations of the same
thing, and `sitl_dashboard.py` now has a Motors tab that supersedes both.

### R4 · Documentation had no index or entry point — **resolved** 2026-08-10
Added `docs/context.md`, `docs/glossary.md`, `docs/architecture.md`,
`docs/README.md` and root `CLAUDE.md`.

### R5 · Commit `62756ff "something something"` — **open** · trivial
Noted for the record. Not worth rewriting published history over.
