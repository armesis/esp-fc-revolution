# ESP-FC SITL Notebook

This file is a running engineering log for the ESP-FC SITL bring-up.
It is intended to be reusable later for a blog post or video walkthrough.

## Goal

Build and run ESP-FC on Ubuntu as a host executable, then connect it to Gazebo using UDP-based I/O bridges.

## Log

### 2026-02-25 - Step 0: Scope

- Agreed to do the SITL migration in clear, incremental steps.
- Immediate focus: get host target selection and runtime config in place before replacing hardware I/O.

### 2026-02-25 - Step 1: Added SITL Target Header

- Added new target header: `lib/Espfc/src/Target/TargetSITL.h`.
- Registered target selection in `lib/Espfc/src/Target/Target.h` under `ESPFC_SITL`.
- Result: codebase now has a dedicated SITL "board personality" instead of reusing `TargetUnitTest`.

### 2026-02-25 - Step 2: Activate SITL Runtime Config Profile

- Added PlatformIO profile `env:sitl_native` in `platformio.ini`.
- Profile defines `-DESPFC_SITL`, which activates `TargetSITL.h` during compile.
- Kept `-DUNIT_TEST` for host-side Arduino API compatibility while runtime shims are still being introduced.
- This step is specifically about runtime defaults/config selection, not full runtime stability yet.

### 2026-02-25 - Step 3: Add CMake Build Path For SITL

- Added top-level `CMakeLists.txt` for host-side SITL build.
- Added `src/sitl_main.cpp` as host executable entrypoint.
- Added `src/sitl_fake_bootstrap.cpp` to provide minimal ArduinoFake runtime behavior early in process startup.
- CMake fetches `ArduinoFake` (tag `0.4.0`) with `FetchContent`, so users do not need PlatformIO.
- Updated `docs/development.md` with CMake configure/build/run commands.
- Adjusted `TargetSITL` default serial function to `SERIAL_FUNCTION_NONE` until UDP/MSP bridge is implemented.

### 2026-02-25 - Step 4: Verify CMake Build

- Verified CMake configure and build work on Ubuntu:
  - `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release`
  - `cmake --build build -j`
- Result: `build/espfc_sitl` is produced successfully.
- Runtime status: process still crashes in flight-loop sensor path (`GyroSensor::rpmFilterUpdate`) due incomplete SITL runtime data/IO emulation; expected at this stage.

### 2026-02-25 - Step 5: Runtime Smoke Test Snapshot

- Re-verified CMake build after integrating SITL target wiring:
  - configure and build still pass
  - executable still starts then crashes before stable loop
- Current host crash stack (gdb): `Filter::reconfigure` -> `GyroSensor::rpmFilterUpdate` -> `GyroSensor::postLoop`.
- Interpretation: build system migration to CMake is complete for this stage; next work is runtime sensor/input emulation and UDP transport.
- Added `build/` to `.gitignore` so CMake artifacts do not clutter version control.

### 2026-02-26 - Step 6: MAVLink Strategy Confirmed

- Decided to implement MAVLink for whole ESP-FC stack (embedded + SITL/HITL), not SITL-only shortcuts.
- Confirmed v1 strategy choices:
  - MAVLink 2 with `minimal` + `common` dialect messages only.
  - RC input via `RC_CHANNELS` only in v1.
  - Rollout starts on ESP32, then ESP8266 and RP2040.
- Added engineering plan doc: `docs/mavlink-roadmap.md`.

### 2026-02-26 - Step 7: Implement MAVLink Runtime + SITL UDP Transport

- Added MAVLink core module under `lib/Espfc/src/Mavlink/`:
  - parser (`MavlinkParser`)
  - codec (`MavlinkCodec`)
  - protocol/CRC helpers (`MavlinkProtocol`)
  - runtime manager (`MavlinkManager`)
- Wired MAVLink processing into serial runtime (`SerialManager`) behind `SERIAL_FUNCTION_TELEMETRY_MAVLINK`.
- Added SITL UDP-backed serial device:
  - `lib/Espfc/src/Device/SerialUdp.h`
  - `lib/Espfc/src/Device/SerialUdp.cpp`
- Switched `TargetSITL` serial0 default function to MAVLink telemetry and mapped it to `SerialUdp`.
- Added MAVLink input adapter (`InputMavlink`) and routed `Input` to use it in HIL mode.
- Added `ModelState` MAVLink state blocks for HIL sensor and RC data.
- Added HIL sensor path in `GyroSensor`/`AccelSensor` to read from incoming `HIL_SENSOR`.
- Added outbound publication of:
  - `HEARTBEAT`
  - `HIL_ACTUATOR_CONTROLS`
- Added inbound handling of:
  - `HIL_SENSOR`
  - `RC_CHANNELS`
  - `COMMAND_LONG` (`MAV_CMD_SET_MESSAGE_INTERVAL` for stream rate control)
- Updated `sitl_main.cpp` loop pacing to use `usleep(1000)` so host loop does not busy-spin.

### 2026-02-26 - Step 8: Stabilization + Verification

- Built with CMake:
  - `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release`
  - `cmake --build build -j`
- Performed SITL UDP smoke test:
  - injected MAVLink `HIL_SENSOR` + `RC_CHANNELS` frames to `127.0.0.1:14560`
  - observed outbound MAVLink IDs: `0` (`HEARTBEAT`) and `93` (`HIL_ACTUATOR_CONTROLS`)
- Added safety behavior for cross-target compatibility:
  - MAVLink HIL mode now defaults on SITL only (`ESPFC_MAVLINK_HIL_DEFAULT=1` in `TargetSITL`)
  - embedded targets can keep MAVLink telemetry enabled without forcing HIL sensor/input override
  - prevents regression of normal hardware IO behavior on real boards

### 2026-03-02 - Step 9: First Gazebo Bridge Implementation

- Added standalone bridge executable: `sim/bridge/espfc_gz_bridge.cpp`.
- Added CMake target `espfc_gz_bridge` (build enabled by default with `ESPFC_BUILD_GZ_BRIDGE=ON`).
- Bridge behavior:
  - subscribes Gazebo topics:
    - IMU (`gz.msgs.IMU`)
    - Magnetometer (`gz.msgs.Magnetometer`)
    - Air pressure (`gz.msgs.FluidPressure`)
  - sends MAVLink to ESP-FC SITL over UDP:
    - `HIL_SENSOR`
    - `RC_CHANNELS`
  - receives MAVLink from ESP-FC SITL:
    - `HIL_ACTUATOR_CONTROLS`
  - publishes Gazebo motor command topic as `gz.msgs.Actuators` (velocity array for 4 motors)
- Default network wiring:
  - bridge local UDP bind: `14540`
  - ESP-FC SITL remote UDP: `127.0.0.1:14560`
- Added CLI configuration for:
  - topic overrides
  - UDP host/ports
  - HIL/RC rates
  - RC channel defaults (`roll/pitch/throttle/yaw` + `aux1..aux4`)
- Local verification:
  - `cmake --build build -j` succeeds with both `espfc_sitl` and `espfc_gz_bridge`
  - `espfc_gz_bridge --help` and short runtime smoke check succeed

### 2026-03-03 - Step 10: Topic Wiring Fix For Custom Model

- Verified custom `my_drone` model motor plugin subscribes to `/my_drone/command/motor_speed` (not `/model/my_drone/command/motor_speed`).
- Updated bridge default motor topic accordingly.
- Confirmed manual publish test works:
  - `gz topic -t /my_drone/command/motor_speed -m gz.msgs.Actuators -p 'velocity: 200 velocity: 200 velocity: 200 velocity: 200'`

### 2026-03-03 - Step 11: SITL Arming Behavior For Bridge Workflow

- Added SITL mode mapping defaults in runtime sanitize:
  - AUX1 high arms (`MODE_ARMED`)
  - AUX1 high also enables `MODE_AIRMODE`
  - higher AUX1 range enables `MODE_ANGLE`
- Updated arming-disable logic for HIL mode:
  - ignore `ESC_PROTOCOL_DISABLED` in MAVLink HIL/SITL
  - ignore startup calibration lock for MAVLink HIL/SITL
- Added bridge RC automation option:
  - `--auto-arm-after <sec>` to force AUX1 transition low -> high at runtime
  - useful because static AUX1 values at startup may keep FC disarmed

### 2026-03-03 - Step 12: Add Dedicated MSP Port For Betaflight

- Added Linux PTY serial backend for SITL:
  - `lib/Espfc/src/Device/SerialPty.h`
  - `lib/Espfc/src/Device/SerialPty.cpp`
- Updated `TargetSITL` serial map:
  - `SERIAL_UART_0` remains MAVLink-over-UDP (`SerialUdp`) for Gazebo bridge.
  - `SERIAL_UART_1` is now MSP (`SerialPty`) for Betaflight/CLI.
- PTY integration creates a stable symlink for tooling:
  - default: `/tmp/espfc_msp`
  - override via env: `ESPFC_SITL_MSP_LINK`
- Updated `docs/development.md` with Betaflight Configurator connection steps.
- Verified MSP path with raw request/response smoke test:
  - sent MSP `API_VERSION` request (`$M<` frame for command `1`)
  - received valid `$M>` response bytes on `/tmp/espfc_msp`

### 2026-03-03 - Step 13: Add QGroundControl MAVLink Compatibility Baseline

- Updated SITL MAVLink UDP transport (`SerialUdp`) to fan out to multiple peers:
  - supports concurrent Gazebo bridge and QGroundControl endpoints.
  - peers are learned from incoming UDP packets and optional fixed remote host env.
- Added MAVLink command handling baseline for GCS interoperability:
  - inbound `COMMAND_LONG` handling now includes:
    - `MAV_CMD_SET_MESSAGE_INTERVAL` (existing behavior retained)
    - `MAV_CMD_COMPONENT_ARM_DISARM` (new)
  - outbound `COMMAND_ACK` added for command responses.
- Added `MANUAL_CONTROL` decoding path in FC MAVLink runtime:
  - maps QGC joystick axes to FC RC channels (`roll/pitch/throttle/yaw`).
- Added minimal MAVLink parameter microservice for GCS compatibility:
  - inbound: `PARAM_REQUEST_LIST`, `PARAM_REQUEST_READ`, `PARAM_SET`
  - outbound: `PARAM_VALUE` stream/responses
  - initial parameter set covers sysid, MAVLink stream intervals, and core PID terms.
- Added standard telemetry messages expected by GCS:
  - outbound `SYS_STATUS` and `ATTITUDE` at configurable rates.
- Added bridge option for external RC ownership:
  - `--no-rc` disables fixed bridge `RC_CHANNELS` publishing so QGC manual control can drive RC inputs.
- Added command-arm switch path integrated into mode evaluation:
  - GCS arm/disarm command can drive `MODE_ARMED` without requiring AUX1 remap hacks.
- Updated development docs with QGroundControl connection steps.
- Verified locally with UDP integration smoke tests:
  - sent `COMMAND_LONG` (`MAV_CMD_COMPONENT_ARM_DISARM`) and received `COMMAND_ACK`.
  - confirmed heartbeat fanout to two independent UDP peers on SITL MAVLink port.
  - confirmed `PARAM_REQUEST_LIST` produces `PARAM_VALUE` responses.

### 2026-03-04 - Step 14: Fix QGC Arm-Denied Edge Cases In SITL

- Addressed SITL/QGC arming denial sources while keeping embedded safety behavior unchanged:
  - `Actuator::updateModeMask()` now respects MAVLink command-arm bypass for `FAILSAFE` and `BOXFAILSAFE` flags in HIL mode.
  - `Actuator::canActivateMode(MODE_ARMED)` now allows MAVLink command-arm in HIL mode when only RC/failsafe/throttle/switch blockers are present.
- Prevented implicit AUX switch activation from missing MAVLink RC channels:
  - `InputMavlink::get()` now defaults AUX channels to `1000` (low) when channel value is unset (`0`).
- Hardened SITL mode condition determinism:
  - In SITL HIL mode, sanitize now resets all actuator conditions before applying SITL defaults for ARM/ANGLE/AIRMODE.
  - avoids inherited/persisted mode conditions (e.g. FAILSAFE switch mappings) from blocking arm.
- Improved MAVLink arm rejection diagnostics:
  - `COMMAND_ACK.result_param2` now returns remaining arming blocker bitmask when arm is denied.
- Verification:
  - rebuilt `espfc_sitl` with CMake.
  - direct UDP MAVLink smoke test confirms `MAV_CMD_COMPONENT_ARM_DISARM` receives `COMMAND_ACK` accepted and heartbeat transitions to armed mode.

### 2026-03-04 - Step 15: Add QGC Guided Takeoff Control (SITL/HIL)

- Added MAVLink nav command intake for takeoff:
  - `COMMAND_INT (75)` decoding support (including CRC extra and parser routing).
  - `MAV_CMD_NAV_TAKEOFF (22)` handling from both `COMMAND_INT` and `COMMAND_LONG`.
- Added SITL takeoff runtime state:
  - stores base altitude, target altitude, control timing, and commanded throttle.
- Implemented a lightweight HIL-only takeoff controller in MAVLink runtime:
  - auto-arms through existing command-arm switch if armable.
  - drives RC throttle override with a simple altitude P+D loop using HIL `pressureAlt`.
  - keeps roll/pitch/yaw centered and sets AUX1 high for SITL default angle/airmode mapping.
  - cancels scripted takeoff when significant manual stick input is detected.
- Kept scope intentionally SITL/HIL only:
  - non-HIL targets return `UNSUPPORTED` for this takeoff path.
- Verification:
  - rebuilt with CMake.
  - UDP smoke test with injected `HIL_SENSOR` + `MAV_CMD_NAV_TAKEOFF` via `COMMAND_LONG`:
    - received `COMMAND_ACK` accepted for command `22`.
    - observed high `HIL_ACTUATOR_CONTROLS` outputs (motors commanded up).
  - repeated same test with `COMMAND_INT` and confirmed identical acceptance/actuation.

### 2026-03-04 - Step 16: QGC Guided UX Compatibility + Startup Hardening

- Updated heartbeat identity/mode metadata for QGC compatibility:
  - autopilot now advertised as `MAV_AUTOPILOT_PX4`.
  - base mode now sets `CUSTOM_MODE`, `GUIDED`, `STABILIZE`, and `MANUAL_INPUT`.
  - custom mode uses PX4-compatible `AUTO_READY` / `AUTO_TAKEOFF` / `AUTO_LOITER` codes.
- Goal of this step:
  - avoid generic `PreFlight` flight-mode interpretation in QGC.
  - keep guided takeoff button available in the Fly view.
- Added SITL startup hardening in UDP serial backend:
  - explicit stderr logs on `socket()`/`bind()` failures.
  - explicit startup log showing actual UDP bind port.
- Reason:
  - duplicate `espfc_sitl` launches previously failed bind silently, causing confusing QGC behavior.

### 2026-03-04 - Step 17: Added One-Command Launcher Script

- Added executable launcher: `sim/launch_all.sh`.
- Script responsibilities:
  - optional clean shutdown of old `gz sim`, `espfc_sitl`, and `espfc_gz_bridge` processes.
  - optional CMake build.
  - deterministic startup order:
    1. `espfc_sitl`
    2. `espfc_gz_bridge`
    3. `gz sim -r sim/model/my_world.sdf`
  - per-run logs under `sim/logs/<timestamp>/`.
  - `Ctrl+C` trap to stop all started processes.
- Modes:
  - `--mode qgc` (default): bridge runs with `--no-rc` for QGC control ownership.
  - `--mode autoarm`: bridge publishes RC and performs auto-arm sequence.

### 2026-03-04 - Step 18: Resolve QGC UDP Bind Conflict

- Changed default SITL MAVLink UDP bind port from `14560` to `14660`.
- Updated related defaults to keep workflow aligned:
  - bridge `--fc-port` default: `14660`
  - launcher `sim/launch_all.sh` default `FC_PORT`: `14660`
- Reason:
  - avoid collision when QGC is configured to bind local UDP `14560`.
- Compatibility:
  - previous behavior remains available via env/CLI overrides:
    - `ESPFC_SITL_UDP_BIND=14560`
    - bridge `--fc-port 14560`

### 2026-03-04 - Step 19: Final Port Topology (Split Bind/Listen)

- Adjusted to a split-port default for cleaner QGC setup:
  - SITL MAVLink bind/listen: `14560`
  - Bridge -> SITL: `14560`
  - QGC UDP link listen/bind: `14660`
- Launcher now sets SITL remote peer to QGC automatically:
  - `ESPFC_SITL_UDP_REMOTE_HOST=127.0.0.1`
  - `ESPFC_SITL_UDP_REMOTE_PORT=14660`
- Result:
  - no SITL/QGC bind collision
  - QGC can still send commands back to SITL once heartbeat stream is received.

### 2026-03-04 - Step 20: Stabilize Guided Takeoff Altitude Hold

- Updated HIL takeoff controller from plain P+D to PI+D with anti-windup.
- Added integral state to MAVLink takeoff runtime:
  - stores accumulated altitude error during takeoff/hold.
  - reset on takeoff start and stop.
- Hold behavior changes:
  - keeps D damping term for climb-rate response.
  - uses reduced P gain inside altitude tolerance band.
  - adds bounded I term to remove steady-state hover-throttle bias.
  - blocks integral windup when throttle output saturates in the wrong direction.
- Motivation:
  - previous controller could reach altitude but drift/fail to hold because it had no integral trim against model thrust bias.

## Notes For Content Creation

- "Target header" in this project means compile-time runtime defaults:
  - pins,
  - serial port map/functions,
  - enabled features,
  - platform limits (gyro rate caps, etc.).
- "Use it for runtime config" means compiling with `ESPFC_SITL` so `ModelConfig` default arrays and feature masks come from the SITL target macros.

### 2026-08-10 - Step 21: Cleanup Audit, Test Harness, Two Real Bugs

Session goal was to orient in the repo, write the missing structural docs, and
start Phase 0 of the autonomy roadmap.

Docs added: `docs/context.md`, `docs/architecture.md`, `docs/glossary.md`,
`docs/open-issues.md`, `docs/roadmap-autonomy.md`, `docs/README.md`, root
`CLAUDE.md`. `docs/superpowers/` renamed to `docs/design/`.

**Finding 1 — the vertical velocity estimate was dead in SITL (A7).**
`vzEst` was computed in `BaroSensor::updateAltitude()`, which is only reached
from `BaroSensor::read()` — and that returns immediately when there is no baro
*device*. SITL has none: altitude arrives over MAVLink and `MavlinkManager`
writes `BaroState` directly. So `vzEst` was permanently 0.0 and the cascaded
controller's inner loop had no velocity feedback at all, degenerating into the
single-loop behaviour the cascade was built to replace. `altitudeBiasSamples`
was likewise never initialised, so the outer loop's convergence gate was reading
an uninitialised value.

This is what the two preceding sign-flip commits (21540b8, dc9d151) were
actually chasing. Both are reverted in effect. The convention is now back to
standard specific force (`- ACCEL_G`), which is what upstream's own
`AccelSensor` asserts through its +ACCEL_G at-rest default and its calibration
seeding and subtracting the same constant. The `<pose>π 0 0</pose>` on the IMU
in `model.sdf` is removed — it was additionally inverting gyro Y and Z, since
the bridge passes `angular_velocity` through unmodified.

Estimation extracted to `Control::AltitudeEstimator`: two-state complementary
filter on the control tick, prediction from world-frame vertical acceleration,
correction against a zero-order-held baro sample, measured and clamped dt, its
own ground reference. Outputs to `state.altEst` (z, vz, valid).

**Finding 2 — the FC armed itself at boot (S5, safety path).**
Caught within a minute of the SITL scenario runner existing. With no arm request
of any kind, `MODE_ARMED` was active for ~64 ms from power-on and motors were
commanded to ~5.6%. Every AUX channel boots at its 1500 neutral, and the preset
mode block binds ARM to AUX1 over 1300-2100, so AUX1 reads "armed" before any RC
frame arrives; in that window rxLoss is undetected, throttle is low, and
`hilMode` suppresses the calibration and motor-protocol gates. Fixed by
asserting `ARMING_DISABLED_BOOT_GRACE_TIME` until RC frames have arrived or a
MAVLink arm command is latched.

**Test infrastructure.** Two layers, both runnable without Gazebo:
- `tests/` — 32 host unit tests under ctest, with a controllable clock so
  time-dependent controllers can be tested deterministically. Covers the MAVLink
  parser/codec, the altitude controller, and the estimator.
- `tools/sitl_scenario.py` — runs the real `espfc_sitl` binary closed-loop
  against a vertical point-mass model over MAVLink UDP. Scenarios: boot,
  estimator, arm, hold, noise.

Both were built because **Gazebo is not installed in the development container**
(`gz-transport13` missing, no apt). The scenario rig is a genuine substitute for
altitude work and no substitute at all for attitude work — it models the
vertical axis only.

Status at end of session: `boot`, `estimator` and `arm` scenarios pass. `hold`
and `noise` are written but had not been run yet. The SDF change is unverified
and needs a Gazebo run.

### 2026-08-10 - Step 22: Closed-Loop Bring-Up Finds Three More Bugs

Ran the `hold` scenario for the first time. It failed spectacularly — the
aircraft climbed to 1635 m and was still accelerating when the run ended. Three
separate defects, each of which alone makes any simulation result meaningless.

**M1 — every truncated MAVLink 2 message was rejected.**
Symptom: `BARO_RAW_M` telemetry frozen at the very first value; a
`PARAM_REQUEST_READ` sent at t=4 s got no reply. The inbound path appeared to
wedge after one frame.

Diagnosis by replaying a byte stream generated by pymavlink's reference v2
encoder through the firmware parser in isolation. The **parser was fine** — it
recovered all six frames. The **decoders** rejected them: MAVLink 2 drops
trailing zero bytes, so `HIL_SENSOR` arrives as 62 bytes rather than 65 whenever
`id` and the top of `fields_updated` are zero, and every decoder had
`if(frame.payload_len < 64) return false;` or a sibling. The firmware could not
accept messages from *any* standards-compliant sender. Only the hand-rolled
Gazebo bridge, which emits full-length payloads, ever worked — which is why this
survived since February.

Fixed by zero-extending the payload in `Parser::finish()` and dropping the
length guards. The pymavlink byte stream is now a checked-in regression test.

**M2 — SITL time was a call counter, not a clock.**
With sensors flowing, `ALT_EST` tracked truth perfectly but `VZ_EST` settled at
0.07 m/s during a true 1.0 m/s climb. Cause: `sitl_fake_bootstrap.cpp` mocked
`micros()` to advance 1000 µs **per call** and `millis()` by 1 ms per call, so
firmware time advanced with how often the code asked rather than with elapsed
time. Every `dt`, loop rate, filter cutoff, PID derivative and telemetry
interval in SITL was wrong by an arbitrary factor.

This one is worth dwelling on: it means **no SITL timing measurement taken
before today was meaningful**, and nothing tuned in simulation could have
transferred to hardware. Replaced with `clock_gettime(CLOCK_MONOTONIC)`. `VZ_EST`
then converged to 1.00 m/s.

**A8 — altitude hold used the wrong throttle scale.**
Still climbing. The estimator was now correct (`alt_est` matched truth to 0.001 m,
`vz_est` reported the true 35 m/s climb) yet the motor output sat pinned at
0.575 and never responded.

Throttle is in **[-1, +1]** everywhere in this pipeline — `Mixer::limitThrust`
says so in a comment. `altHoldLoop()` assumed [0, 1]: a centred stick read as
-0.5 (a near-maximum descend command, which is why the target ran down to its
0 m clamp), the hover baseline of 0.5 was actually 75 % throttle, and with the
delta clamped to -0.4 the lowest output reachable was 55 %. The aircraft could
only ever climb.

Rewritten in [-1, +1]. Result:

```
 t=13.0  stick centres, target freezes at 6.80 m
 t=15.5  z=6.89  vz=+0.06  motor=0.487
 t=20.5  z=6.80  vz=-0.00  motor=0.503
 t=29.9  z=6.80  vz=-0.00  motor=0.500   <- exactly hover thrust
```

Zero steady-state error, the I-term converging on hover thrust by itself. With
15 cm of Gaussian baro noise the hold is 0.007 m RMS.

**Reflection.** All three bugs were invisible to unit tests — each one lived in
the seam between components, and two of them lived in the simulation harness
rather than the firmware. The scenario runner paid for itself within an hour of
existing. The previous session's conclusion that "the estimator was dead in
SITL" (A7) was correct but incomplete: even after fixing it, two more layers of
broken infrastructure sat underneath.

Status: 5/5 SITL scenarios and 34 host unit tests green. Alt hold genuinely
works on the vertical axis for the first time.

---

### 2026-08-29 — Collapsing the two altitude controllers (A2), and what fell out of it

**Goal.** Phase 0, step 0.4: delete the second altitude controller so one control
law owns the vertical axis, and make `MODE_ALTITUDE_HOLD` reachable from an AUX
switch.

**The A2 fix itself was straightforward.** `MavlinkManager::updateTakeoffControl()`
had its own PI+D writing throttle in microseconds into synthetic RC channels,
which re-entered at the top of the pipeline; `altHoldLoop()` then read that as a
*climb-rate command* and walked its target upward, while `AltController`
overwrote the throttle the takeoff controller had just computed. Deleting the
control law and having `MAV_CMD_NAV_TAKEOFF` set a target on the one controller
took about an hour, most of it spent on frames — the old code compared
`baro.altitude` against a target derived from `altEst.z`, and those sit on
different references.

The interesting part is what happened when the new scenario ran.

**First run of `takeoff`: climbs to 50 m against a 4 m command.**

```
  peak height during climb: 24.89 m
  hold: mean 41.20 m (target 4.0 m, error +37.20 m), drift +17.86 m
  FC target during hold: 5.02 m, spread 0.000 m
```

Note the last line: the *target* was rock steady at 5.02 m. So A2 was fixed —
nothing was walking the setpoint any more — and the aircraft was simply not
tracking it.

**A wrong diagnosis, recorded because it was wrong.** The 10 Hz outer loop steps
the velocity setpoint, and the D term was computed on the velocity *error*, so
each step was differentiated across one 1 kHz tick and multiplied by the loop
rate. That is a real bug (**A10**), it was fixed, and the fix made the scenario
*worse* — 77 m instead of 41 m. Derivative kick was real but it was not what was
driving the runaway.

**The decisive experiment**, and it should have been the first thing tried rather
than the third: run the identical flight with the D gain zeroed.

```
kd=0                 final z    5.17   mean  5.18   motor min 0.500 max 0.501
kd=0.1 (default)     final z   23.69   mean 20.43   motor min 0.150 max 0.906
```

With D off, the takeoff is textbook — settles on target, motor pinned at exactly
hover. With D on, the motor bangs between idle and full every tick. Ten seconds
of evidence beat an hour of reasoning about the control law.

**The cause was issue A5, which the register had filed as "low".** `_dt` was
snapshotted once from `1/loopTimer.rate` — the loop's *nominal* period — while
`AltitudeEstimator` advances `vz` over the interval that *actually* elapsed.
`Kd * dvz / _dt` was therefore a ratio of two different clocks. The register's
own wording was "fine while the loop rate is stable", which quietly assumes the
loop rate *is* the tick interval. Nothing ever checked that.

No unit test could have caught it: every test advanced the clock by exactly the
nominal period, so the two clocks agreed by construction. The new
`test_dt_follows_measured_interval` deliberately makes them disagree.

**Why stick-driven hold never showed it.** With small errors the setpoint steps
are small and the resulting kicks are symmetric — they average out, and `hold`
measured 0.002 m RMS while this was live. A step command makes them one-sided.
Every previous "altitude hold works" result was true and also concealed an
unstable D term.

**After the fix**, from the ground, armed, throttle idle, `MAV_CMD_NAV_TAKEOFF` 4 m:

```
=== takeoff ===
  peak height during climb: 4.55 m (target 4.00 m)
  hold: mean 4.00 m (target 4.00 m, error +0.00 m), drift -0.01 m, RMS 0.002 m

=== takeoff_althold ===        <- the exact A2 trigger: FC_ALT_EN set beforehand
  hold: mean 4.18 m (target 4.18 m, error -0.00 m), drift +0.00 m, RMS 0.001 m
```

14 % overshoot, zero steady-state error, and the two variants are
indistinguishable — which is the point of the second one.

**Reflection.** Three things worth carrying forward.

First, *severity labels assigned without a measurement are guesses.* A5 sat at
"low" for three weeks and was a stability bug the whole time.

Second, *the bug in the seam again.* A1, A7, M1, M2, A8 and now A5 all lived
between two components that were each individually defensible. Six for six. Unit
tests keep not finding these because a unit test instantiates one side of the
seam and mocks the other into agreement.

Third, *cheap decisive experiments before expensive reasoning.* Zeroing one gain
took 40 seconds and settled a question that two rounds of code reading had got
wrong.

Status: 7/7 SITL scenarios, 39 host unit tests, both now running in CI. Guided
takeoff works closed-loop. Still nothing on real hardware, and still nothing that
tests attitude or rate control.
