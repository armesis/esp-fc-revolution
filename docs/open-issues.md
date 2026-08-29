# Open Issues & Technical Debt Register

Findings from the 2026-08-10 audit of the Wave 2 autonomy work. Each item has an
ID so commits and discussion can reference it (`fix(alt-hold): resolve A1 …`).

Status values: **open** · **in progress** · **resolved** · **wontfix**

---

## A — Control & estimation correctness

### A1 · Contradictory vertical-acceleration sign fixes — **resolved** 2026-08-10
**Finding.** Two consecutive commits fixed the *same symptom* in two *different*
places, leaving the system double-corrected:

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

**Resolution:** standard specific force adopted, `- ACCEL_G` in firmware, IMU
pose rotation removed from the SDF. `tests/test_altitude_estimator.cpp` pins the
convention against upstream's own at-rest default and calibration logic, and
covers level / climbing / free-fall / tilted cases.

Investigating this turned up the actual root cause, which was not a sign at all —
see **A7**. The `+ ACCEL_G` commit was treating a symptom of a dead estimator.

⚠️ **Unverified:** the SDF change cannot be tested without Gazebo, which is not
available in the development container. The reasoning is that Gazebo's IMU
reports specific force in the sensor frame — +9.81 on Z at rest for an unrotated
Z-up sensor — which matches the firmware convention exactly, and that the π
rotation about X was additionally inverting gyro Y and Z (the bridge passes
`angular_velocity` through unmodified, `espfc_gz_bridge.cpp:607-609`). Needs a
Gazebo run to confirm.

### A2 · Two competing altitude controllers — **resolved** 2026-08-29 · high
`Control/AltController` (cascaded, writes `setpoint.rate[AXIS_THRUST]` as
normalised throttle) and `MavlinkManager::updateTakeoffControl()`
(`MavlinkManager.cpp:444`, PI+D, writes synthetic RC channel values in µs) both
control altitude, on different signals (`altitudeFiltered` vs `altitude`), at
different rates, with independent integrators and no arbitration.

If `FC_ALT_EN` is set while a guided takeoff is running, the takeoff controller's
throttle enters as a stick input, which `altHoldLoop()` then reads as a *climb-rate
command* — and also overwrites the throttle the takeoff controller just set.

**Resolution:** the takeoff control law is deleted. `MAV_CMD_NAV_TAKEOFF` sets a
target on `AltController` (in the estimator frame — the old code mixed
`baro.altitude` and `altEst.z`, which sit on different references) and
`updateTakeoff()` keeps only the parts that are not a control law: liveness
checks, synthetic RC, and arrival detection. Its synthetic RC now holds throttle
at centre, so nothing on that path expresses a thrust at all.

Sequencing beyond "climb, then hold" is deliberately left to the Phase 4
navigation state machine. Design spec:
[`2026-08-29-single-altitude-controller-design.md`](design/specs/2026-08-29-single-altitude-controller-design.md).

Regression: the `takeoff` and `takeoff_althold` scenarios. The second is the
exact combination that triggered this issue and must stay indistinguishable from
the first.

### A3 · `MODE_ALTITUDE_HOLD` is declared but never used — **resolved** 2026-08-29 · medium
The flight mode exists in `ModelConfig.h:97` and takes a slot in the mode mask,
but nothing reads it. Altitude hold is actually gated by `baro.altHoldEnabled`,
which is only writable via MAVLink `PARAM_SET`. So the feature cannot be bound to
an AUX switch, cannot be entered from a real transmitter, and does not participate
in `Actuator`'s mode-activation and arming logic.

**Resolution:** `altHoldLoop()` enters on `isModeActive(MODE_ALTITUDE_HOLD) ||
baro.altHoldEnabled`. The two are OR'd rather than one overriding the other, so a
pilot's switch works with no GCS attached and a guided takeoff works on an
airframe with no spare AUX channel.

`Actuator::canActivateMode()` now blocks the mode until `altEst.valid`, so it
participates in mode-activation logic like every other mode. Because a MAVLink
`PARAM_SET` bypasses `Actuator` entirely, `altHoldLoop()` checks validity again
for that path.

⚠️ The SITL default AUX mapping (`Model.h`) still binds only `MODE_ARMED`,
`MODE_ANGLE` and `MODE_AIRMODE` to AUX1, so the switch path is not exercised by
any scenario. It needs a bench or Gazebo check before it is trusted.

### A7 · The vertical velocity estimate was dead in SITL — **resolved** 2026-08-10 · high
Found while investigating A1, and the real cause of the alt-hold misbehaviour
that A1's two commits were chasing.

`vzEst` was computed in `BaroSensor::updateAltitude()`. That method is only
reached from `BaroSensor::read()`, which returns immediately when there is no
barometer *device* — and in SITL there is none: altitude arrives over MAVLink and
`MavlinkManager::handleHilSensor()` writes `BaroState` directly. `BaroSensor::begin()`
returns early for the same reason.

So in every SITL session to date:
- `vzEst` was permanently `0.0`, meaning the cascaded controller's inner loop had
  **no velocity feedback at all** — it degenerated into P+I+D on the outer loop's
  own 10 Hz staircase output, which is the single-loop behaviour the cascade was
  built to replace;
- `altitudeBiasSamples` was never initialised by `BaroSensor::begin()`, so the
  outer loop's convergence gate was passing on an uninitialised value.

**Resolution:** estimation extracted to `Control::AltitudeEstimator`, which runs
on the control tick and consumes `baro.altitudeRaw` + a new `baro.sampleCount`,
so it works identically whether samples come from a driver or from MAVLink. It
owns its own ground reference, so it no longer depends on `altitudeBias`.
Regression test: `test_works_when_altitude_arrives_over_mavlink`.

### A8 · Altitude hold used the wrong throttle scale — **resolved** 2026-08-10 · high
`setpoint.rate[AXIS_THRUST]`, `output.ch[AXIS_THRUST]` and `input.ch[AXIS_THRUST]`
are all in **[-1, +1]** — centre stick 0, idle -1, full +1. `Mixer::limitThrust`
says so in a comment (`// thrust range is [-1, 1]`).

`Controller::altHoldLoop()` assumed [0, 1] throughout:
- `stick = input.ch[AXIS_THRUST] - 0.5f` — so a centred stick read as -0.5, i.e.
  a near-maximum *descend* command, and the target ran down to its 0 m clamp;
- `setpoint.rate[AXIS_THRUST] = clamp(0.5f + delta, 0.f, 1.f)` — a hover
  baseline of 0.5 is **75 % throttle**, and with `delta` clamped to -0.4 the
  lowest output the controller could ever command was 55 % throttle.

The aircraft therefore climbed continuously, at full authority, no matter what
the estimator or the controller said. In the closed-loop scenario it reached
460 m and was still accelerating when the run ended.

**Resolution:** `altHoldLoop()` works in [-1, +1] — stick deadband around 0,
climb-rate mapping over the full ±1 travel, and the controller output written
directly with no baseline. `AltController`'s authority clamp becomes ±0.8, the
equivalent span in the wider scale. Regression: the `hold` and `noise`
scenarios now settle to zero steady-state error with the motor converging on
exactly hover thrust.

Note this is why the `0..1` claim in the CLAUDE.md landmine list was wrong; it
has been corrected.

### A9 · `altEst.valid` latches true and never falls — **open** · medium
`AltitudeEstimator` sets `valid` once the ground reference converges and never
clears it. There is therefore no way for a consumer to tell a live estimate from
one whose barometer stopped producing samples ten seconds ago — `_baroHeld` simply
goes stale and the filter integrates accelerometer bias against a frozen
reference.

Everything that consumes `z`/`vz` checks `valid` as instructed, which makes this
worse, not better: the check reads as a liveness guarantee and is not one.

**Action:** fall back to invalid when `baro.sampleCount` has not advanced for N
sample periods, and give the alt-hold path a defined behaviour on that transition
(rule 7). Phase 1 work; the fallback of "disable, return throttle to the stick"
already exists in `stopTakeoff()` and `altHoldLoop()`.

### A10 · Derivative kick on the velocity setpoint — **resolved** 2026-08-29 · medium
Found while fixing **A5**, and independent of it. The inner loop's D term was
computed on the velocity *error*. The outer loop steps `_vzSp` at 10 Hz, and
differentiating a step across one 1–4 kHz tick multiplies it by the loop rate:
with `altKdVz = 0.1` at 1 kHz, a 0.01 m/s setpoint step alone produces a 1.0
throttle command, past the 0.8 authority clamp.

**Resolution:** derivative on measurement — `-Kd * d(vz)/dt` — so a setpoint step
contributes nothing to D. Pinned by `test_no_derivative_kick_on_setpoint_step`,
with `test_derivative_opposes_acceleration` to keep the term doing its job.

### A4 · `AltController` outer loop is P-only with no feedforward — **open** · low
Acceptable for a first cut, but it means steady-state altitude error is rejected
only by the inner loop's integrator, which is also carrying the hover-throttle
trim. Expect slow settling. Revisit once A1/A2 are resolved and it can actually
be measured.

### A5 · `AltController::_dt` is captured once at `init()` — **resolved** 2026-08-29 · filed low, was actually high
`AltController::init()` snapshotted `1/loopTimer.rate`. The inner loop's D-term
and integrator used that fixed value rather than measured elapsed time.

**This was filed as low severity and that was wrong.** `AltitudeEstimator`
advances `vz` over the interval that actually elapsed, so `Kd * dvz / _dt` was a
ratio of two different clocks. In SITL the mismatch is large enough that the D
term alone drives the output to opposite authority clamps on successive ticks:
the first guided-takeoff scenario climbed past 100 m against a 4 m command,
bang-banging between full throttle and idle the whole way. Setting `ALT_KD_VZ` to
0 made the identical flight settle exactly on target with the motor at hover,
which is what identified the term.

Stick-driven altitude hold never exposed it: its errors stay small, the resulting
kicks are symmetric, and they average out. A step command makes them one-sided.

**Resolution:** `dt` is measured from `micros()` each tick and clamped to
[0.1 ms, 20 ms], the same bounds `AltitudeEstimator` uses. Pinned by
`test_dt_follows_measured_interval`.

**Lesson worth keeping:** "fine while the loop rate is stable" assumed the loop
rate *is* the tick interval. Nothing checked that, and no test could have caught
it, because every unit test advanced the clock by exactly the nominal period.

### A6 · No `dt` guard on the vzEst complementary filter — **resolved** 2026-08-10
`AltitudeEstimator` measures elapsed time from `micros()` and clamps it to
[0.1 ms, 20 ms], so a stalled loop cannot turn into a large integration step.
Covered by `test_large_time_gap_does_not_explode`.

---

## M — MAVLink & SITL infrastructure

### M1 · Every truncated MAVLink 2 message was rejected — **resolved** 2026-08-10 · high
MAVLink 2 senders drop trailing zero bytes from the payload; the receiver is
required to zero-extend before decoding. Every decoder in `MavlinkCodec.cpp`
instead rejected any payload shorter than the full field definition
(`if(frame.payload_len < 64) return false;` and seven siblings).

Consequence: the firmware silently ignored inbound messages from **every
standards-compliant sender**. A `HIL_SENSOR` from pymavlink or PX4 arrives as 62
bytes rather than 65 whenever `id` and the top bytes of `fields_updated` are
zero, so it was dropped. Likewise `COMMAND_LONG` (20 bytes rather than 33 for a
typical arm command) and `RC_CHANNELS` when `rssi` is 0. Only the hand-rolled
Gazebo bridge, which emits full-length payloads, ever got through — which is why
this survived so long.

The frame parser was never at fault; it recovered all frames correctly.

**Resolution:** `Parser::finish()` now zero-extends the payload to the full
buffer, so the truncation rule is owned in one place, and the decoders read
fixed offsets unconditionally. Regression tests replay a byte stream generated
by pymavlink's reference v2 encoder (`test_pymavlink_v2_stream_is_accepted`) and
check the zero-extension does not leak a previous frame's payload
(`test_payload_tail_is_zeroed_between_frames`).

### M2 · SITL time was a call counter, not a clock — **resolved** 2026-08-10 · high
`src/sitl_fake_bootstrap.cpp` mocked `micros()` to advance 1000 µs **on every
call** and `millis()` by 1 ms, so the firmware's notion of time advanced with
how often the code happened to ask rather than with elapsed time.

Consequence: in SITL every `dt`, loop rate, filter cutoff, PID derivative,
telemetry interval and rate-limit gate was wrong by an arbitrary factor set by
the call pattern. Nothing measured or tuned in simulation could transfer to
hardware. Observed concretely: the altitude estimator settled to a climb rate of
0.07 m/s while the aircraft was climbing at a true 1.0 m/s; with a real clock it
converges to 1.00 m/s.

**Resolution:** both now read a monotonic host clock via `clock_gettime`.
(POSIX rather than `<chrono>` because `Arduino.h` defines `round()` and `abs()`
as macros, which breaks the chrono headers.)

---

## S — Structure & layering

### S1 · Control state lives in `BaroState` — **in progress** · high
`ModelState.h` puts altitude-hold gains (`altKp`, `altKpVz`, `altKiVz`,
`altKdVz`), the enable/init flags and the target inside the *barometer sensor*
struct. The estimator state (`vzEst`, `altitudePrev`) has been moved out to
`state.altEst` as part of S2; the control state has not. The stated reason in the design spec was
"so `MavlinkManager` can set them via `Model&` without needing a new reference" —
i.e. convenience, not design.

**Action:** introduce `AltitudeControlState` / `AltitudeEstimatorState` (or a
general `NavState`) and move these out. This is the enabling refactor for
everything in Phases 2–4: horizontal position control will need the same kind of
home, and it must not end up in `GpsState`.

### S2 · Estimation embedded in a sensor driver — **resolved** 2026-08-10
Extracted to `Control::AltitudeEstimator`, called once per control tick from
`SensorManager::preLoop()` (which is on both the single-core and multi-core
paths). It is a two-state complementary filter: prediction integrates
world-frame vertical acceleration every tick, correction pulls both states
toward a zero-order-held barometer sample continuously, so the 20-50 Hz baro
against a 1-4 kHz loop no longer produces a staircase to differentiate.
Outputs land in `state.altEst` (`z`, `vz`, `valid`).

### S3 · `hilMode` conflates "simulated sensors" with "SITL build" — **open** · medium
`hilMode` currently gates: sensor injection, RC source selection, failsafe
suppression, and about seven arming-disabled flags in `Actuator.cpp`. Real HITL on
ESP32 hardware needs sensor injection *without* blanket arming bypass.

**Action:** split into `sensorsExternal` (where sensor data comes from) and an
explicit, narrower `armingBypass` that is compiled out on non-SITL targets.

### S5 · The FC armed itself at boot in SITL — **resolved** 2026-08-10 · safety path
Found by the `boot` SITL scenario. With **no arm request of any kind**, the
aircraft entered `MODE_ARMED` for roughly 64 ms from power-on and commanded the
motors to ~5.6 % (airmode idle).

Cause: `Input::begin()` initialises every AUX channel to its 1500 neutral, and
the `ESPFC_DEV_PRESET_MODES` block that `TargetSITL.h` enables binds `MODE_ARMED`
to AUX1 in the range 1300-2100. So AUX1 reads "armed" before any RC frame
arrives. In that window nothing else objects: `rxLoss` has not been detected
yet, throttle is low, and `hilMode` suppresses the calibration and motor-protocol
gates.

Hardware today is protected by the calibration gate, which `hilMode` is what
turns off — so this becomes a real hazard the moment HIL is enabled on hardware
for genuine HITL (see **S3**).

**Resolution:** `ARMING_DISABLED_BOOT_GRACE_TIME` (declared but previously
unused) is now asserted until at least 5 RC frames have been received, unless a
MAVLink arm command has explicitly been latched. Regression: the `boot` scenario
asserts nothing arms and no motor is commanded above idle.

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

### T1 · Zero test coverage of fork work — **resolved** 2026-08-10 · high
`test/` contained only upstream tests. Nothing covered the MAVLink
parser/codec, the altitude controller, or the vertical velocity estimator —
despite a native toolchain being available and the MAVLink roadmap listing
"Phase 5 — Verification" as the remaining gap since February.

**Resolution:** `tests/` builds under ctest against `espfc_core`, with
`tests/support/HostTest` providing Arduino stubs and an absolute controllable
clock so time-dependent controllers are testable deterministically. 36 tests:

| Suite | Tests | Covers |
|---|---|---|
| `test_altitude_estimator` | 15 | accel sign convention, reference convergence, climb/descent tracking, sub-baro-interval accel response, time-gap clamping, the MAVLink-fed path |
| `test_mavlink_codec` | 12 | encode/parse round trips, CRC rejection, truncation, resync, v2 payload truncation against a pymavlink-generated fixture, 200k-byte noise run |
| `test_alt_controller` | 9 | output clamping, anti-windup, reset, estimator-validity gating, velocity feedback |

Run with `cmake --build build -j && ctest --test-dir build`.

Still missing: the attitude and rate loops, the mixer, and `Actuator`'s arming
logic have no fork-side tests. Upstream's `test/` suite covers some of this and
still runs via `pio test -e native`.

### T2 · No regression harness for SITL — **resolved** 2026-08-10 (for the vertical axis) · medium
Every claim of "alt hold works" in `sitl-notebook.md` was a manual observation.

`tools/sitl_scenario.py` now runs the real `espfc_sitl` binary closed-loop
against a vertical point-mass model over MAVLink UDP — no Gazebo, no graphics,
so it runs in CI. Scenarios: `boot` (nothing arms unbidden), `estimator`,
`arm`, `hold`, `noise`.

All five scenarios pass as of 2026-08-10. `hold` settles to zero steady-state
error with the motor converging on exactly hover thrust; `noise` holds through
15 cm of baro noise at 0.007 m RMS.

The rig found A8, M1 and M2 within its first hour of existence.

Remaining: it models the **vertical axis only** — level attitude, no torques,
four motor commands averaged into one collective thrust. It says nothing about
attitude or rate control. A Gazebo-based scenario is still needed for that, and
Gazebo is not available in the development container.

### T3 · CI does not build SITL — **resolved** 2026-08-29 · medium
`.github/workflows/platformio.yml` builds embedded targets only. The CMake/SITL
path — the one all current development uses — was unverified in CI, as was the
Gazebo bridge.

**Resolution:** `.github/workflows/sitl.yml` configures and builds SITL, runs
`ctest`, and runs the closed-loop scenarios, on every push and pull request. Kept
separate from upstream's workflow so the upstream diff stays surgical.

⚠️ Still not covered: the Gazebo bridge, which needs `gz-transport13` on the
runner. Left out deliberately rather than installed for every push — revisit if
the bridge starts changing often.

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
