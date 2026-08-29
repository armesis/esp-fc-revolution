# Differences from esp-fc (upstream)

This file tracks every change made in **esp-fc-revolution** relative to the
upstream project [esp-fc by rtlopez](https://github.com/rtlopez/esp-fc).

The fork diverges at upstream commit `65e9a1d` (Merge pull request #174 –
docs).  All changes were introduced in two commits on this fork:

| Commit | Summary |
|--------|---------|
| `28c411d` | Add SITL, MAVLink, UDP/PTY serial and extended tuning features |
| `8bc4629` | Add SITL dashboard and joystick monitor scripts |

---

## 1. New subsystems

### 1.1 SITL (Software-In-The-Loop) simulation target

A complete SITL build environment was added so the flight-controller firmware
can run as a native Linux process instead of on embedded hardware.

| Path | Description |
|------|-------------|
| `lib/Espfc/src/Target/TargetSITL.h` | SITL target header – replaces hardware HAL macros (`IRAM_ATTR`, timer pins, etc.) with no-ops for native builds |
| `src/sitl_main.cpp` | Native main entry-point that boots the fc loop in a host process |
| `src/sitl_fake_bootstrap.cpp` | Shims ArduinoFake API for SITL (serial, wire, SPI stubs) |
| `CMakeLists.txt` | CMake build for the SITL target (compiles the full library tree against a host toolchain) |
| `platformio.ini` | New `[env:sitl_native]` environment (`platform = native`, defines `ESPFC_SITL` and `UNIT_TEST`) |
| `lib/Espfc/src/Device/SerialDeviceAdapter.h` | `UNIT_TEST` template specialisations so `SerialDeviceAdapter<Serial_>` compiles against ArduinoFake |

### 1.2 Gazebo simulation bridge

| Path | Description |
|------|-------------|
| `sim/bridge/espfc_gz_bridge.cpp` | Gazebo–SITL bridge: reads actuator outputs from the SITL process over UDP/PTY and drives Gazebo motor plugins; injects simulated IMU/baro back as MAVLink HIL_SENSOR messages |
| `sim/model/model.sdf` | Gazebo drone model (body, four rotors, physics parameters) |
| `sim/model/model.config` | Gazebo model manifest |
| `sim/model/my_world.sdf` | Simple Gazebo world file |
| `sim/model/*.mtl` | Material files for BLDC motors, body, and propellers |
| `sim/model/mass properties.pdf` | Reference mass/inertia data used to tune the SDF |
| `sim/launch_all.sh` | Shell script that starts Gazebo, the bridge, and the SITL process together |
| `sim/# terminal 0: clean old processes.sh` | Helper to kill leftover sim processes between runs |

### 1.3 MAVLink subsystem

A full MAVLink v1/v2 implementation was written from scratch.  It handles
HIL (Hardware-In-the-Loop) sensor injection, RC override, heartbeat
keep-alive, attitude telemetry, and GCS arm/disarm commands.

| Path | Description |
|------|-------------|
| `lib/Espfc/src/Mavlink/MavlinkProtocol.h/.cpp` | Message type definitions and constants for the MAVLink messages used (HEARTBEAT, HIL_SENSOR, HIL_ACTUATOR_CONTROLS, RC_CHANNELS_OVERRIDE, COMMAND_LONG, ATTITUDE, etc.) |
| `lib/Espfc/src/Mavlink/MavlinkParser.h/.cpp` | Byte-level MAVLink frame parser (v1 and v2) |
| `lib/Espfc/src/Mavlink/MavlinkCodec.h/.cpp` | Serialiser/deserialiser for each supported message type |
| `lib/Espfc/src/Mavlink/MavlinkManager.h/.cpp` | High-level manager: processes incoming frames, drives telemetry output, turns `MAV_CMD_NAV_TAKEOFF` into a target for the altitude controller, exposes `process()` called from `SerialManager` |
| `lib/Espfc/src/Device/InputMavlink.h/.cpp` | `InputDevice` implementation that converts `MavlinkState::rc` channel data to the standard RC channel array consumed by `Input` |

### 1.4 UDP and PTY serial devices

Two new `SerialDevice` implementations let the SITL build (and the Gazebo
bridge) communicate over standard POSIX interfaces instead of UART hardware.

| Path | Description |
|------|-------------|
| `lib/Espfc/src/Device/SerialUdp.h/.cpp` | UDP socket serial adapter – binds a local port, provides `read()`/`write()`/`available()` compatible with `SerialDevice` |
| `lib/Espfc/src/Device/SerialPty.h/.cpp` | POSIX PTY serial adapter – opens a pseudo-terminal master/slave pair; useful for connecting GCS tools (Mission Planner, QGC) on the same host |

---

## 2. Modified files

### 2.1 Model / configuration / state

#### `lib/Espfc/src/ModelConfig.h`
- **New flight mode** `MODE_ALTITUDE_HOLD` added to `enum FlightMode` (between
  `MODE_BLACKBOX_ERASE` and `MODE_COUNT`).
- **Code style**: all `enum` and `struct` definitions reformatted from
  flat-namespace C style to proper C++17 scoped members inside `namespace
  Espfc { … }` (no behaviour change, pure refactor).
- **SITL PID defaults**: comment block documenting that inner-loop PID defaults
  are intentionally halved relative to Betaflight hardware defaults for the
  SITL environment.

#### `lib/Espfc/src/ModelState.h`
Five new state structures were added:

```
MavlinkHilSensorState  – mirrors a HIL_SENSOR message (accel, gyro, mag,
                          baro fields, validity flags, timestamps)
MavlinkRcState         – mirrors an RC_CHANNELS_OVERRIDE message
MavlinkTakeoffState    – guided takeoff: a setpoint source for the altitude
                         controller plus arrival detection, not a controller
MavlinkState           – top-level MAVLink runtime state (hilMode flag,
                          commandArmSwitch latch, telemetry interval
                          counters, nested hil/rc/takeoff sub-states)
```

Altitude hold fields added to the baro state block:

```cpp
float        altitudeFiltered;    // 2 Hz IIR low-pass output for altitude hold
Utils::Filter altitudeIirFilter;  // owned filter instance
bool         altHoldEnabled;
bool         altHoldInit;
float        altHoldTarget;
float        altHoldThrottle;
MavlinkState mavlink;             // top-level MAVLink runtime state
```

#### `lib/Espfc/src/Model.h`
Minor additions to wire the new `MavlinkState` and altitude-hold fields into
the model accessors used throughout the codebase.

### 2.2 Control

#### `lib/Espfc/src/Control/Pid.h`
Three scaling constants added for the altitude-hold PID:

```cpp
constexpr float ALT_PTERM_SCALE = 0.005f;  // throttle / m
constexpr float ALT_ITERM_SCALE = 0.001f;  // throttle / (m·s)
constexpr float ALT_DTERM_SCALE = 0.001f;  // throttle / (m/s)
```

#### `lib/Espfc/src/Control/Controller.h` and `Controller.cpp`
- New method `altHoldLoop()` declared and implemented, called every outer-loop tick.
- It owns target management only; the control law lives in `Control::AltController`
  (see below). Stick input adjusts the target at up to +/- 2 m/s with a 10 %
  deadband, clamped to 0–50 m, in the pipeline's `[-1, +1]` throttle units.
- Entered on `isModeActive(MODE_ALTITUDE_HOLD) || baro.altHoldEnabled` — an AUX
  switch or a MAVLink `PARAM_SET`, neither overriding the other — and additionally
  requires `altEst.valid`. Without a converged estimate the mode does not engage
  and throttle stays with the stick.
- State is reset cleanly on disarm or mode deactivation to prevent integrator
  wind-up on re-arm.

#### `lib/Espfc/src/Control/AltController.h` and `.cpp` (new)
Cascaded altitude controller, entirely fork-side. Outer loop at 10 Hz turns
altitude error into a velocity setpoint; inner loop on every tick turns velocity
error into a throttle delta in `[-1, +1]`, clamped to +/- 0.8. `dt` is measured
from `micros()` per tick and clamped, and the D term is taken on the measurement
rather than the error — both of which are load-bearing for stability, not
refinements (see issues **A5** and **A10**).

#### `lib/Espfc/src/Control/AltitudeEstimator.h` and `.cpp` (new)
Two-state complementary filter for height and climb rate, running on the control
tick and correcting continuously against a zero-order-held baro sample. Replaces
estimation that upstream does not have and that this fork previously embedded in
`BaroSensor`.

#### `lib/Espfc/src/Control/Actuator.cpp`
`canActivateMode()` gains a `MODE_ALTITUDE_HOLD` case: the mode cannot be
activated until `baro.present && altEst.valid`.

MAVLink HIL arming bypass logic added to `updateArmingDisabled()`,
`updateModeMask()`, and `canActivateMode()`:

- When `mavlink.hilMode && mavlink.commandArmSwitch` is true, the following
  arming-blocked flags are suppressed so a GCS command can arm the SITL
  aircraft without a physical RC transmitter or throttle-low requirement:
  - `ARMING_DISABLED_FAILSAFE`
  - `ARMING_DISABLED_RX_FAILSAFE`
  - `ARMING_DISABLED_THROTTLE`
  - `ARMING_DISABLED_BOXFAILSAFE`
  - `ARMING_DISABLED_ARM_SWITCH`
- `ARMING_DISABLED_CALIBRATING` is also suppressed in HIL mode (sensor
  calibration is skipped because sensor data comes from the simulator).
- `ARMING_DISABLED_MOTOR_PROTOCOL` is suppressed in HIL mode (no physical ESC
  is needed; motor outputs are sent as MAVLink actuator controls).

### 2.3 Sensors

#### `lib/Espfc/src/Sensor/GyroSensor.cpp`
- `begin()` no longer returns early when no hardware gyro device is found, if
  `mavlink.hilMode` is set – the sensor pipeline is still initialised so HIL
  data can flow through it.
- Hardware-specific calls (`setDLPFMode`, `setRate`) are guarded by an
  `if(_gyro)` check.

#### `lib/Espfc/src/Sensor/AccelSensor.cpp`
- Same pattern as GyroSensor: `begin()` proceeds when `mavlink.hilMode` is
  true even without a physical device.
- `read()` short-circuits to inject HIL accel data from `mavlink.hilSensor`
  when `mavlink.hilMode` is set, bypassing the hardware read entirely.

#### `lib/Espfc/src/Sensor/BaroSensor.cpp`
- `begin()` initialises a second, slower IIR filter
  (`altitudeIirFilter`, 2 Hz PT1) dedicated to the altitude-hold loop.
- `updateAltitude()` now also updates `baro.altitudeFiltered` through this
  second filter in addition to the existing `baro.altitude`.

### 2.4 Input / RC

#### `lib/Espfc/src/Input.h` and `Input.cpp`
- `Device::InputMavlink _mavlink` member added.
- `getInputDevice()` returns `&_mavlink` when `mavlink.hilMode` is active,
  routing RC channel data from MAVLink RC_CHANNELS_OVERRIDE instead of a
  hardware serial receiver.
- `failsafe()` suppresses RX-loss failsafe (sets `rxLoss = false`,
  `rxFailSafe = false`, calls `failsafeIdle()`) when the MAVLink HIL arm
  command latch is active.

### 2.5 Serial / communications

#### `lib/Espfc/src/SerialManager.h` and `SerialManager.cpp`
- `MavlinkManager _mavlink` member added to `SerialManager`.
- `begin()` calls `_mavlink.begin()`.
- `update()` calls `_mavlink.process(port, stream)` for every serial port that
  has `SERIAL_FUNCTION_TELEMETRY_MAVLINK` in its function mask.

---

## 3. New tooling scripts

| File | Description |
|------|-------------|
| `motor_ui_server.py` | HTTP server that exposes a browser-based motor test UI; connects to the FC via MSP over serial/UDP and lets the user spin individual motors from a web page |
| `msp_motor_ui.py` | Terminal-based MSP motor UI (curses); direct predecessor / lower-level alternative to `motor_ui_server.py` |
| `sitl_dashboard.py` | Real-time SITL monitoring dashboard (curses/rich); displays attitude, sensor data, PID outputs, and MAVLink stats streamed from the running SITL process |
| `joystick_monitor.py` | Reads a Linux joystick device (`/dev/input/jsX`) and forwards axis/button events as MAVLink RC_CHANNELS_OVERRIDE messages to the SITL process for manual flight testing without physical hardware |
| `bin/bbread.py` | (pre-existing, unchanged) Betaflight blackbox log reader |

---

## 4. New documentation

| File | Content |
|------|---------|
| `docs/development.md` | Developer guide for the SITL workflow: building with CMake, running the Gazebo bridge, connecting QGroundControl |
| `docs/mavlink-roadmap.md` | Planned MAVLink feature roadmap and current implementation status |
| `docs/sitl-notebook.md` | Step-by-step SITL session notebook with example commands and expected outputs |

---

## 5. Summary of features vs. upstream

| Feature | esp-fc (upstream) | esp-fc-revolution |
|---------|:-----------------:|:-----------------:|
| Hardware targets (ESP32/ESP8266/RP2040) | yes | yes |
| SITL / native Linux build | no | **yes** |
| Gazebo simulation bridge | no | **yes** |
| MAVLink telemetry & HIL sensor injection | no | **yes** |
| UDP serial device | no | **yes** |
| PTY serial device | no | **yes** |
| MAVLink RC input (RC_CHANNELS_OVERRIDE) | no | **yes** |
| GCS arm/disarm via MAVLink COMMAND_LONG | no | **yes** |
| Altitude-hold flight mode | no | **yes** |
| Browser motor test UI | no | **yes** |
| SITL monitoring dashboard | no | **yes** |
| Joystick-to-MAVLink forwarding | no | **yes** |
