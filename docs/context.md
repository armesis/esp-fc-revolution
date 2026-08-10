# Project Context — ESP-FC Revolution

> **Read this first.** It is the single source of truth for *why this fork exists*,
> *what state it is in*, and *what we are building next*. Update it whenever the
> answer to one of those three questions changes.

Last reviewed: 2026-08-10

---

## 1. What this project is

`esp-fc-revolution` is a fork of [**esp-fc**](https://github.com/rtlopez/esp-fc)
by rtlopez — a Betaflight-compatible, ESP32-class flight controller firmware for
DIY quadcopters. Upstream is an excellent *manual* flight controller: it closes
the rate loop and the angle loop, and that is where it stops.

**The goal of this fork is to make it fly autonomously.**

Concretely: add the outer control layers — altitude, velocity, position — plus
the state estimation and navigation glue they need, so that the firmware can
hold a position, fly to a coordinate, and take off / land without a human on the
sticks.

### The design bet

PX4 and ArduPilot already do this. They are also ~1M lines, need a Cortex-A-class
companion or a fat F7/H7, and are hard to reason about end-to-end. The bet here
is:

> **A cascaded controller stack of ~2–3k lines, running on an ESP32, can deliver
> the *flight capability* of PX4 (position hold, guided takeoff, waypoint flight)
> without its complexity — by choosing a much narrower feature set and one
> well-understood estimator per axis instead of a general-purpose EKF.**

What we deliberately *do not* try to match:
- General airframe support (VTOL, fixed wing, rover, boat). **Quad X only.**
- A full EKF24 / multi-sensor fusion framework.
- Full mission protocol, geofencing, camera/gimbal, payload, ROS integration.
- GCS feature parity. We support enough MAVLink for QGroundControl to be useful.

What we *do* want to match:
- Rock-solid altitude hold and position hold.
- Guided takeoff / land / goto.
- Behaviour that degrades safely when a sensor drops out.
- Tunable via a real parameter system, testable in simulation before flight.

---

## 2. Where the project is right now

The fork diverged from upstream at commit `65e9a1d`. Since then two waves of work
landed:

### Wave 1 — simulation & transport (works, mostly stable)
- **SITL target**: the firmware compiles and runs as a native Linux process
  (`build/espfc_sitl`) via CMake + ArduinoFake.
- **Gazebo bridge** (`sim/bridge/espfc_gz_bridge.cpp`): pumps Gazebo IMU / mag /
  baro into the FC as MAVLink `HIL_SENSOR`, pumps motor outputs back out as
  Gazebo `Actuators` messages.
- **MAVLink stack** written from scratch (`lib/Espfc/src/Mavlink/`): parser,
  codec, manager. Enough for QGroundControl to connect, arm, and see attitude.
- **UDP and PTY serial devices**, so SITL can speak MAVLink over UDP and MSP over
  a pseudo-terminal (Betaflight Configurator connects to `/tmp/espfc_msp`).
- **Python tooling**: `sitl_dashboard.py` (live telemetry TUI/dashboard),
  `joystick_monitor.py` (host joystick → MAVLink RC), motor test UIs.

### Wave 2 — first autonomy attempt (partial, structurally messy)
- A **vertical velocity estimator** (`vzEst`, complementary filter of baro
  derivative + world-frame accel) living inside `BaroSensor::updateAltitude()`.
- A **cascaded altitude controller** (`Control/AltController`): outer 10 Hz
  altitude→climb-rate loop, inner loop-rate climb-rate→throttle-delta loop.
- A **separate, competing takeoff controller** inside `MavlinkManager`
  (`updateTakeoffControl()`) that drives altitude by *synthesising RC channel
  values*.
- MAVLink parameter plumbing for the four alt-hold gains.
- Telemetry of setpoints / PID outputs as `NAMED_VALUE_FLOAT`.

**Wave 2 is what needs cleaning.** It works well enough to demo, but it was built
incrementally without an owning architecture, so it has two controllers for the
same axis, control gains stored inside a sensor state struct, and simulator-shaped
hacks in shared firmware code. See `docs/open-issues.md` for the itemised list.

### What is verified vs. assumed

| Claim | Status |
|---|---|
| SITL builds and runs on Linux | **verified** (`cmake --build build -j`, binary starts clean) |
| Firmware builds for ESP32 targets | assumed — CI runs PlatformIO, not re-checked since Wave 2 |
| MAVLink round-trip with QGC works | reported in `docs/sitl-notebook.md`, not re-verified |
| Alt hold holds altitude in Gazebo | reported, but the last two commits contradict each other (see open issue **A1**) |
| Any of Wave 2 works on real hardware | **never flown.** No HITL, no bench test. |
| Unit test coverage of Wave 2 | **none.** `test/` contains upstream tests only. |

---

## 3. The target architecture

The end state is a conventional cascade, in the PX4 mould, with each layer owning
one physical quantity and a clean setpoint interface to the layer below:

```
        NAVIGATION            (mission / guided: goto, takeoff, land, RTL)
             │  position setpoint  [m, NED]
             ▼
        POSITION  CONTROL     P on position error
             │  velocity setpoint  [m/s, NED]
             ▼
        VELOCITY  CONTROL     PID on velocity error
             │  acceleration setpoint  [m/s²] → tilt + thrust
             ▼
        ATTITUDE  CONTROL     P on attitude error          ← upstream "outer loop"
             │  angular rate setpoint  [rad/s]
             ▼
        RATE      CONTROL     PID on rate error            ← upstream "inner loop"
             │  torque/thrust demand  [-1..1]
             ▼
        MIXER  →  MOTORS
```

Fed by:

```
        STATE ESTIMATOR
          attitude  (upstream Fusion: Madgwick/Mahony/complementary)  ✅ exists
          altitude + climb rate   (baro + accel)                      🟡 exists, ad hoc
          horizontal position + velocity (GPS/optical flow + accel)   ❌ missing
```

Today only the bottom two boxes and a rough altitude/climb-rate estimate exist.
**Everything above the attitude layer is either missing or improvised.**

For the file-by-file mapping of where this lives today, see
[`docs/architecture.md`](architecture.md).

---

## 4. Guiding principles for this fork

These are the rules the cleanup and everything after it should follow. They exist
because Wave 2 broke each of them at least once.

1. **One controller per physical axis.** If two pieces of code can write the same
   setpoint, that is a bug, not a feature.
2. **Control state lives in control structs.** Gains and integrators do not belong
   in `BaroState`. Sensor structs hold measurements.
3. **No simulator-shaped constants in shared firmware code.** If SITL needs a
   different sign or scale, fix it in the simulator, the bridge, or behind an
   explicit target macro — never by editing a formula that real hardware also runs.
4. **Estimation is separate from control.** `BaroSensor` should not contain a
   complementary filter that a controller depends on. Estimators are their own
   objects with their own tests.
5. **Every new control law ships with a host-side unit test.** The SITL build
   already gives us a native toolchain; there is no excuse.
6. **Parameters go through one system.** Right now there are three (ModelConfig /
   CLI / MSP, the hardcoded MAVLink param table, and raw fields on `BaroState`).
   New tunables use the real config system and get exposed to MAVLink from there.
7. **Safety degrades, it does not fail open.** Every outer-layer mode must define
   what it does when its estimate goes stale, and that fallback must be to a mode
   the pilot can fly.
8. **Upstream compatibility is an asset.** Keep diffs against rtlopez/esp-fc
   surgical and documented (`docs/differences-from-esp-fc.md`), so upstream fixes
   can still be merged.

---

## 5. Where we go from here

The proposed staging is in [`docs/roadmap-autonomy.md`](roadmap-autonomy.md).
Summary of the phases:

| Phase | Theme | Outcome |
|---|---|---|
| **0** | Cleanup & foundations | One alt controller, estimators extracted, unit tests, params unified |
| **1** | Trustworthy altitude | Altitude hold that survives a Gazebo hover for 5 min without drift |
| **2** | Horizontal estimation | Local NED position/velocity estimate from GPS+accel (SITL first) |
| **3** | Position control | Position hold / loiter |
| **4** | Navigation | Guided takeoff, land, goto — one owner, one state machine |
| **5** | Hardware | HITL, then bench, then a real flight |

**Phase 0 is where the next session starts.** It is not optional: Phases 1–5 all
build on the layers Wave 2 left tangled.

---

## 6. Working agreements

- Development branch: `claude/esp-fc-autonomous-cleanup-iz0o0j`.
- Conventional commits (`feat(alt-hold):`, `fix(baro):`, `docs:`, `refactor:`).
- `docs/sitl-notebook.md` is an append-only engineering log — a narrative of what
  was tried and what happened. Keep writing it; it is the raw material for the
  eventual blog/video.
- `docs/context.md` (this file), `docs/architecture.md` and `docs/open-issues.md`
  are *living* documents that describe the present. Rewrite them, do not append.
- Design specs and implementation plans go in `docs/design/` with a date prefix.
