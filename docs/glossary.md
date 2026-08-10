# Glossary — ESP-FC Revolution

Terms used across this codebase, its docs, and its commit messages. Three
vocabularies collide here: **Betaflight/esp-fc** (inherited), **PX4/ArduPilot**
(where we are heading), and **MAVLink** (the wire protocol). This file maps them
onto each other so the same concept is not described three ways in three files.

---

## 1. Control stack

| Term | Meaning |
|---|---|
| **Cascade / cascaded control** | Nested control loops where each loop's *output* is the next inner loop's *setpoint*. Position → velocity → acceleration → attitude → angular rate → motors. Each loop runs at or below the rate of the one inside it. |
| **Setpoint** | The commanded value for a controlled quantity. In this codebase, `Model::state.setpoint`. |
| **Inner loop** (esp-fc) | The **angular rate** controller. `Controller::innerLoop()`, gains in `state.innerPid[]`. Runs at loop rate (up to 4 kHz on hardware, 1 kHz typical in SITL). PX4 calls this the *rate controller*. |
| **Outer loop** (esp-fc) | The **attitude/angle** controller. `Controller::outerLoop()`, gains in `state.outerPid[]`. Converts an angle setpoint into a rate setpoint. PX4 calls this the *attitude controller*. ⚠️ Confusingly, "outer" here means *attitude*, not *position*. |
| **Rate controller** | Synonym for esp-fc's inner loop. Prefer this term in new code. |
| **Attitude controller** | Synonym for esp-fc's outer loop. Prefer this term in new code. |
| **Velocity controller** | Not yet implemented for XY. For Z it exists as the inner half of `AltController`. |
| **Position controller** | Not implemented. Would convert a position setpoint into a velocity setpoint. |
| **ACRO** | Flight mode where stick input commands *angular rate* directly. Rate loop only. |
| **ANGLE / self-level** | Flight mode where stick input commands *lean angle*. Attitude loop + rate loop. |
| **AIRMODE** | Betaflight feature keeping attitude authority at zero throttle by allowing the mixer to scale outputs rather than clipping. |
| **TPA** | *Throttle PID Attenuation*. Scales rate-loop gains down at high throttle to prevent high-frequency oscillation. `Controller::getTpaFactor()`. |
| **I-term windup** | Integrator accumulating error while the output is saturated, so the controller overshoots badly when it desaturates. Every integrator in this codebase must have explicit anti-windup. |
| **Deadband** | Stick region around centre treated as zero, so a slightly off-centre stick does not command drift. |
| **Feedforward (F-term)** | Term proportional to setpoint *rate of change*, added to reduce lag. `PidConfig.F`. |

---

## 2. Estimation

| Term | Meaning |
|---|---|
| **State estimator** | Anything that turns raw sensor data into the quantities the controllers need (attitude, altitude, velocity, position). |
| **Fusion** | esp-fc's attitude estimator: `Control/Fusion.cpp`. Supports Madgwick, Mahony, complementary and LERP modes. Outputs a quaternion + Euler angles. |
| **Complementary filter** | Cheap sensor fusion: high-pass one signal, low-pass another, add them. Used for altitude and climb rate — trusts integrated accelerometer short-term, baro long-term. |
| **`AltitudeEstimator`** | `Control/AltitudeEstimator.{h,cpp}`. Two-state complementary filter run once per control tick: prediction integrates world-frame vertical acceleration, correction pulls both states toward a zero-order-held baro sample. Writes `state.altEst`. |
| **`state.altEst`** | The altitude estimate: `z` (height in m above the startup reference, positive up), `vz` (climb rate in m/s, positive up), and `valid`. **Nothing may act on `z` or `vz` until `valid` is true.** |
| **Ground reference** | The baro altitude averaged over the estimator's first 40 samples, subtracted thereafter, so `altEst.z` means *height above where it started* rather than above sea level. Owned by `AltitudeEstimator` so it works whether samples come from a driver or from MAVLink. |
| **`altitudeFiltered`** | Legacy: bias-corrected baro altitude through a 2 Hz PT1 filter. Superseded by `altEst.z` for control. Still populated. |
| **Specific force** | What an accelerometer actually measures: acceleration *minus* gravity in the sensor frame. At rest it reads +1 g along the up-axis (sign depends on axis convention). Getting this sign wrong is the single most common bug in this repo's history. |
| **NED / ENU** | Coordinate frames. **NED** = North-East-Down (PX4, MAVLink standard). **ENU** = East-North-Up (ROS, Gazebo default). Mixing them silently inverts things. Any new position code must state which frame it uses. |
| **Body frame vs world frame** | Body frame moves with the aircraft; world (or "earth", "inertial") frame does not. `VectorFloat::getRotated(quaternion)` maps body → world. |
| **EKF** | Extended Kalman Filter. PX4's approach to state estimation. **Explicitly out of scope for this fork** — we use per-axis complementary filters instead. |

---

## 3. Simulation & test

| Term | Meaning |
|---|---|
| **SITL** | *Software In The Loop*. The firmware compiled as a native Linux binary (`build/espfc_sitl`), with a simulator supplying sensors and consuming motor commands. No hardware. |
| **HITL / HIL** | *Hardware In The Loop*. Real flight-controller hardware running real firmware, but sensors and actuators are simulated over a link. In this codebase `hilMode` is the flag; note it is currently used for the **SITL** path too. |
| **Gazebo** | The physics simulator (`gz sim`). Model in `sim/model/model.sdf`, world in `sim/model/my_world.sdf`. |
| **Bridge** | `sim/bridge/espfc_gz_bridge.cpp`. Translates between Gazebo topics and MAVLink UDP. Gazebo IMU/mag/baro → `HIL_SENSOR` → FC; FC motor outputs → Gazebo `Actuators`. |
| **ArduinoFake** | Host-side stub of the Arduino API, so firmware code that calls `micros()`, `Serial`, etc. links natively. Fetched by CMake at configure time. |
| **Target** | Compile-time board personality: pin map, serial port functions, feature mask, rate caps. `lib/Espfc/src/Target/Target*.h`. SITL is just another target (`TargetSITL.h`, selected by `-DESPFC_SITL`). |
| **Launcher** | `sim/launch_all.sh`. Starts SITL, bridge and Gazebo in order, with per-run logs. `--mode qgc` (QGC owns RC) or `--mode autoarm` (bridge fakes RC and arms). |
| **Scenario runner** | `tools/sitl_scenario.py`. Runs the real `espfc_sitl` binary closed-loop against a **vertical-axis-only** point-mass model over MAVLink UDP. No Gazebo, no graphics, so it runs in CI. Exercises estimation, altitude control, arming and transport — not attitude or rate control. |

---

## 4. Protocols & transports

| Term | Meaning |
|---|---|
| **MAVLink** | The GCS/autopilot wire protocol. This fork implements a hand-written subset (v1 and v2 framing, `minimal`+`common` message set) in `lib/Espfc/src/Mavlink/`. |
| **Payload truncation** | MAVLink 2 senders drop trailing zero bytes from a payload, so a message is routinely shorter than its field definition. Receivers must zero-extend before decoding. `Parser::finish()` does this; decoders must never re-add minimum-length checks (issue **M1**). |
| **MSP** | *MultiWii Serial Protocol*. What Betaflight Configurator speaks. Used for config, tuning and blackbox. Upstream feature, preserved. |
| **CRSF** | Crossfire — an RC link protocol (also carries telemetry). Upstream feature. |
| **`HIL_SENSOR` (107)** | Inbound MAVLink message carrying simulated accel/gyro/mag/baro. The path by which Gazebo drives the FC. |
| **`HIL_ACTUATOR_CONTROLS` (93)** | Outbound message carrying motor commands. |
| **`RC_CHANNELS` (65) / `RC_CHANNELS_OVERRIDE`** | Inbound RC stick values in microseconds. |
| **`MANUAL_CONTROL` (69)** | Inbound normalised stick values, what QGC's virtual joystick sends. |
| **`NAMED_VALUE_FLOAT` (251)** | Outbound generic debug telemetry — a name and a float. How this fork streams setpoints, PID outputs, `ALT_EST`, `VZ_EST`, etc. to the dashboard and to `tools/sitl_scenario.py`. |
| **`PARAM_SET` / `PARAM_VALUE`** | MAVLink parameter protocol. Currently backed by a hardcoded 19-entry table in `MavlinkManager.cpp` (see open issue **P1**). |
| **`COMMAND_LONG` (76) / `COMMAND_INT` (75)** | Generic command messages. Used for arm/disarm (`MAV_CMD_COMPONENT_ARM_DISARM`), takeoff (`MAV_CMD_NAV_TAKEOFF`), stream rates. |
| **QGC** | QGroundControl, the ground control station we test against. |
| **PTY** | Pseudo-terminal. SITL exposes MSP on one (`/tmp/espfc_msp`) so Betaflight Configurator can connect to the simulated FC. |

---

## 5. Codebase objects

| Term | Meaning |
|---|---|
| **`Model`** | The god object. Holds `config` (persisted settings) and `state` (runtime). Passed by reference into essentially everything. |
| **`ModelConfig`** | Persisted, user-tunable configuration. Saved to flash, exposed via CLI/MSP. |
| **`ModelState`** | Runtime state: sensor readings, filters, setpoints, mode flags, MAVLink state. Not persisted. |
| **`BaroState`** | Barometer state — *and*, currently, altitude-hold gains and controller flags. That second part is a known structural wart (open issue **S1**). |
| **`Mixer`** | Converts roll/pitch/yaw/thrust demands into per-motor outputs for the configured frame (Quad X). |
| **`Actuator`** | Handles arming logic, mode activation, and arming-disabled flags. |
| **`Controller`** | Owns the control loops: `outerLoop()` (attitude), `innerLoop()` (rate), `altHoldLoop()` (altitude). |
| **`AltController`** | The cascaded altitude controller added by this fork. `Control/AltController.{h,cpp}`. |
| **`MavlinkManager`** | Message dispatch, telemetry scheduling, parameter table — *and* a second altitude/takeoff controller (open issue **A2**). |
| **`SerialManager`** | Routes each physical/virtual serial port to its configured function (MSP, MAVLink telemetry, blackbox…). |
| **`FAST_CODE_ATTR`** | Macro placing hot functions in IRAM on ESP targets. No-op on SITL/RP2040. |
| **`AXIS_THRUST`** | Index 3 in the axis/channel arrays. `setpoint.rate[AXIS_THRUST]` does not hold a rate at all — it holds throttle in **`[-1, +1]`** (centre stick `0`, idle `-1`, full `+1`), the same scale as `input.ch[AXIS_THRUST]` and `output.ch[AXIS_THRUST]`. Legacy naming, and a trap: see issue **A8**. |

---

## 6. Naming conventions to use in new code

To stop the vocabulary drifting further:

- Say **rate loop** and **attitude loop**, not "inner"/"outer", in new code and docs.
- Prefix state-estimate fields with what they are, not where they came from:
  `altEst`, `vzEst`, `posEstNed`, `velEstNed` — not `baroAltitude2`.
- All angles in **radians**, all distances in **metres**, all velocities in **m/s**,
  all times in **microseconds** (`uint32_t`, matching `micros()`), inside the
  firmware. Convert at the protocol edge only.
- State frames get an explicit suffix: `...Ned`, `...Body`, `...Enu`.
- Every gain field carries its units in a trailing comment, e.g.
  `float kpVz; // throttle / (m/s)`.
