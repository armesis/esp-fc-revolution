# Architecture — as it exists today

A map of the running system, so you do not have to re-derive it by grepping.
For where we *want* to end up, see [`context.md`](context.md) §3.

Last reviewed: 2026-08-10 (against commit `0fc7743`)

---

## 1. Repository layout

```
lib/Espfc/src/        the firmware. everything below is relative to here
  Espfc.{h,cpp}         top-level object; owns the main update() tick
  Model.h               god object: config + state, passed everywhere
  ModelConfig.h         persisted settings (flash, CLI, MSP)
  ModelState.h          runtime state (sensors, setpoints, modes, mavlink)
  Control/              controllers  — Controller, AltController, Pid, Rates, Fusion, Actuator
  Sensor/               sensor drivers + estimation — Gyro, Accel, Mag, Baro, Gps, Voltage
  SensorManager.*       sensor scheduling
  Device/               hardware drivers + serial transports (incl. SerialUdp, SerialPty)
  Mavlink/              hand-written MAVLink parser/codec/manager        [fork]
  Connect/              MSP, CLI, buzzer, LED, VTX
  Output/               Mixer, mixer tables
  Blackbox/             flight log recording
  Target/               per-board compile-time personality (incl. TargetSITL.h) [fork]
  Utils/                filters, math, storage, stats, timers

src/                  entry points: main.cpp (Arduino), sitl_main.cpp + shims  [fork]
sim/                  Gazebo model, world, bridge, launcher                    [fork]
test/                 host unit tests, upstream's (run via `pio test -e native`)
tests/                host unit tests for fork work, under ctest               [fork]
tools/                sitl_scenario.py — headless closed-loop SITL scenarios   [fork]
docs/                 you are here
*.py (repo root)      SITL dashboard, joystick bridge, motor test UIs          [fork]
```

`[fork]` marks what does not exist upstream.

---

## 2. The main loop

`Espfc::update()` — single-core path (SITL, ESP8266, RP2040); the ESP32 dual-core
path splits the same work across two tasks via a queue.

```
gyro timer fires  (up to 4 kHz hw / ~1 kHz SITL)
 └─ SensorManager::update()          read gyro
    └─ loopTimer.syncTo(gyroTimer)   → control tick
       ├─ Controller::update()
       │    ├─ outerLoop()      angle setpoint → rate setpoint      (attitude loop)
       │    ├─ altHoldLoop()    altitude → throttle setpoint        [fork]
       │    └─ innerLoop()      rate setpoint → torque demand       (rate loop)
       ├─ Mixer::update()       demands → per-motor output
       ├─ Blackbox::update()
       ├─ Input::update()       RC frames → normalised stick values
       └─ Actuator::update()    arming, mode activation
    └─ SensorManager::updateDelayed()   one non-gyro sensor per tick
                                        (accel / mag / baro / voltage) + Fusion
 └─ SerialManager::update()      MSP, CLI, MAVLink, blackbox serial
```

Key consequences:

- **Baro runs far slower than the control loop** — roughly 20–50 Hz vs 1 kHz.
  Any controller reading a baro-derived signal every tick is reading a staircase.
  This is exactly the bug the cascaded `AltController` was written to fix.
- **`Fusion` (attitude) updates on the delayed path**, one tick behind the gyro read.
- **`Controller::update()` is the only place that writes `state.setpoint`** — or it
  should be. `MavlinkManager` currently violates this indirectly (see below).

---

## 3. Control data flow, today

```
                         ┌──────────────────────────────────────────┐
 RC / MAVLink ──────────▶│ state.input.ch[]      normalised sticks   │
                         └──────────────────────────────────────────┘
                                        │
              ┌─────────────────────────┴────────────────────────┐
              ▼                                                  ▼
   outerLoop()  (ANGLE mode)                          outerLoop()  (ACRO)
   angle sp → outerPid[] → rate sp                    stick → rates → rate sp
              │                                                  │
              └─────────────────────┬────────────────────────────┘
                                    ▼
                      state.setpoint.rate[ROLL|PITCH|YAW]
                      state.setpoint.rate[THRUST]  ← throttle in [-1,+1]
                                    │
                    ┌───────────────┘
                    ▼
       altHoldLoop()  ── if baro.altHoldEnabled ──▶ OVERWRITES setpoint.rate[THRUST]
                    │        AltController: altEst.z → vz setpoint → throttle
                    ▼
                innerLoop()   rate sp vs gyro → innerPid[] → output.ch[]
                    ▼
                 Mixer  →  motors
```

And, in parallel, bypassing all of the above:

```
   MavlinkManager::updateTakeoffControl()
        PI+D on baro.altitude  →  throttle in microseconds
        →  writes state.mavlink.rc.channels[THRUST] directly
        →  Input reads those as if they were real RC
        →  re-enters the diagram at the very top
```

**Two controllers, same axis, different units, different signals, no arbitration.**
This is open issue **A2** and the top item of the cleanup.

---

## 4. Estimation, today

| Quantity | Where computed | Quality |
|---|---|---|
| Attitude (quaternion, Euler) | `Control/Fusion.cpp` | Upstream, mature, trusted |
| Angular rate | `Sensor/GyroSensor.cpp` + filter chain | Upstream, mature |
| Height (`altEst.z`) | `Control/AltitudeEstimator` | Two-state complementary filter on the control tick; own ground reference |
| Climb rate (`altEst.vz`) | `Control/AltitudeEstimator` | Same filter; verified closed-loop against truth in `tools/sitl_scenario.py` |
| Altitude (`altitude`, `altitudeFiltered`) | `Sensor/BaroSensor::updateAltitude()` | Legacy baro-rate signals, no longer used for control |
| Horizontal position | — | **does not exist** |
| Horizontal velocity | — | **does not exist** |
| GPS | `Sensor/GpsSensor.cpp` parses into `state.gps` | Parsed but **not fused into anything** |

Estimation was extracted from `BaroSensor` in 2026-08 (issues **S2**, **A7**): it
previously ran as a side effect of the baro driver's altitude update, which meant
it never ran at all in SITL, where there is no baro device and altitude arrives
over MAVLink. `AltitudeEstimator` now runs from `SensorManager::preLoop()` on
every control tick and consumes `baro.sampleCount` to detect fresh samples,
so the hardware and MAVLink paths behave identically.

The alt-hold **gains** still live in `BaroState` (issue **S1**, open).

---

## 5. The SITL path

```
 Gazebo (gz sim)
   │  IMU / magnetometer / air-pressure topics
   ▼
 espfc_gz_bridge                          sim/bridge/espfc_gz_bridge.cpp
   │  MAVLink HIL_SENSOR over UDP → 127.0.0.1:14560
   ▼
 espfc_sitl                               build/espfc_sitl
   │  SERIAL_UART_0 = MAVLink over UDP   (SerialUdp, bind 14560)
   │  SERIAL_UART_1 = MSP over PTY       (SerialPty, /tmp/espfc_msp)
   │  hilMode=1 by default (ESPFC_MAVLINK_HIL_DEFAULT)
   │    → AccelSensor/GyroSensor inject HIL data instead of reading hardware
   │    → Input reads InputMavlink instead of a hardware receiver
   │    → Actuator suppresses several arming-disabled flags
   │  MAVLink HIL_ACTUATOR_CONTROLS out
   ▼
 espfc_gz_bridge → Gazebo /my_drone/command/motor_speed

 alongside:
   QGroundControl  ←→ UDP 14660   (heartbeat, params, commands, telemetry)
   sitl_dashboard.py               (NAMED_VALUE_FLOAT telemetry visualisation)
   joystick_monitor.py             (host joystick → RC over MAVLink)
```

Build:
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release   # add -DESPFC_BUILD_GZ_BRIDGE=OFF without Gazebo
cmake --build build -j
./build/espfc_sitl
```

`hilMode` is doing double duty as "we are in SITL" and "sensors come over the
wire". Those are not the same thing, and separating them is a prerequisite for
real HITL on ESP32 hardware.

---

## 6. Where the fork touches upstream code

Kept deliberately small so upstream merges stay possible. Full detail in
[`differences-from-esp-fc.md`](differences-from-esp-fc.md); the load-bearing
touch points are:

| File | Fork change | Risk |
|---|---|---|
| `Control/Controller.{h,cpp}` | `altHoldLoop()` + `_altController` member | low |
| `Control/Actuator.cpp` | arming-flag suppression under `hilMode` | **medium** — safety path |
| `Sensor/AccelSensor.cpp`, `GyroSensor.cpp` | `begin()`/`read()` bypass when `hilMode` | medium |
| `Sensor/BaroSensor.cpp` | second IIR filter, `sampleCount` | low (estimator extracted) |
| `Control/AltitudeEstimator.{h,cpp}` | new — height/climb-rate estimator | new file, no upstream conflict |
| `Input.{h,cpp}` | `InputMavlink` device + failsafe suppression | **medium** — safety path |
| `SerialManager.{h,cpp}` | MAVLink port routing | low |
| `ModelState.h` | MAVLink state structs, alt-hold fields on `BaroState` | low (structurally ugly) |
| `ModelConfig.h` | `MODE_ALTITUDE_HOLD` enum + reformatting | low (enum is unused — issue **A3**) |

The three **medium**-risk entries all weaken safety interlocks behind a runtime
flag. They are correct for SITL and untested anywhere else.
