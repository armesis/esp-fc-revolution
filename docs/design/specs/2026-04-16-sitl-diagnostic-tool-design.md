# SITL Diagnostic Tool Design

**Date:** 2026-04-16
**Status:** Approved

## Goal

Extend `sitl_dashboard.py` with three capabilities to support drone tuning in SITL:

1. PID telemetry from the FC — rate setpoints, angle setpoints, and PID outputs
2. A new TUNING tab — setpoint-vs-actual graphs for rate and angle loops
3. Fixed, working motor control — independent per-motor sliders wired to `MSP_SET_MOTOR`, plus per-motor time-series graphs on the Motors tab

---

## Section 1: FC Firmware — Telemetry

### Approach

Extend `MavlinkManager::publish()` in `lib/Espfc/src/Mavlink/MavlinkManager.cpp` with a new periodic telemetry block, mirroring the existing baro block (`BARO_TELEMETRY_INTERVAL_US`).

### New constant

```cpp
static constexpr uint32_t PID_TELEMETRY_INTERVAL_US = 20000; // 50 Hz
```

### New timestamp field in `MavlinkState` (`ModelState.h`)

```cpp
uint32_t lastPidTelemetryUs = 0;
```

### Signals emitted (all as `NAMED_VALUE_FLOAT`, msg 251)

| Name (≤10 chars) | Source | Units |
|---|---|---|
| `RRATE_SP` | `state.setpoint.rate[AXIS_ROLL]` × toDeg | dps |
| `PRATE_SP` | `state.setpoint.rate[AXIS_PITCH]` × toDeg | dps |
| `YRATE_SP` | `state.setpoint.rate[AXIS_YAW]` × toDeg | dps |
| `ROLL_SP` | `state.setpoint.angle[AXIS_ROLL]` × toDeg | deg |
| `PITCH_SP` | `state.setpoint.angle[AXIS_PITCH]` × toDeg | deg |
| `RPID_OUT` | `state.output.ch[AXIS_ROLL]` | −1..1 |
| `PPID_OUT` | `state.output.ch[AXIS_PITCH]` | −1..1 |
| `YPID_OUT` | `state.output.ch[AXIS_YAW]` | −1..1 |

The block fires every 20 ms unconditionally (no presence check needed — these values are always valid when the FC is running). `state.setpoint` is populated by `Controller.cpp` each loop iteration.

### Actuals (already received)

The `ATTITUDE` message (msg 30, already decoded by `dec_att()`) provides:
- `roll`, `pitch`, `yaw` in rad → convert to deg for display
- `rollrate`, `pitchrate`, `yawrate` in rad/s → convert to dps for display

No firmware change is needed for the actuals.

---

## Section 2: Dashboard — New TUNING Tab

### Location

New tab `"TUNING"` inserted between `"SENSORS"` and `"CLI"` in the tab bar.

### Data state

Extend `Dashboard.__init__()` with:

```python
self.rrate_sp = 0.0; self.prate_sp = 0.0; self.yrate_sp = 0.0
self.roll_sp   = 0.0; self.pitch_sp  = 0.0
self.rpid_out  = 0.0; self.ppid_out  = 0.0; self.ypid_out  = 0.0
```

Extend `_on_mav()` handler for msg 251 to route the new names:

```python
elif mid == 251:
    r = dec_named_value_float(pl)
    if r:
        name, val = r
        if   name == 'RRATE_SP': self.rrate_sp = val
        elif name == 'PRATE_SP': self.prate_sp = val
        elif name == 'YRATE_SP': self.yrate_sp = val
        elif name == 'ROLL_SP':  self.roll_sp  = val
        elif name == 'PITCH_SP': self.pitch_sp = val
        elif name == 'RPID_OUT': self.rpid_out = val
        elif name == 'PPID_OUT': self.ppid_out = val
        elif name == 'YPID_OUT': self.ypid_out = val
        # existing baro names unchanged
```

### Graphs

Five rate/angle graphs, three PID output graphs — all `RollingGraph`, same canvas-based pattern as the Sensors tab.

**Rate loop (y-range ±500 dps):**
- Roll Rate: 2 lines — setpoint (`#f59e0b` orange) + actual roll rate (`GR` red)
- Pitch Rate: 2 lines — setpoint (orange) + actual pitch rate (`GG` green)
- Yaw Rate: 2 lines — setpoint (orange) + actual yaw rate (`GB` blue)

**Angle loop (y-range ±90 deg):**
- Roll Angle: 2 lines — setpoint (orange) + actual roll (`GR` red)
- Pitch Angle: 2 lines — setpoint (orange) + actual pitch (`GG` green)

**PID outputs (y-range −1..1):**
- Roll PID Out (`GR`)
- Pitch PID Out (`GG`)
- Yaw PID Out (`GB`)

Each graph has numeric readouts for both lines (setpoint and actual) alongside.

### Scrollability

8 graphs × ~140px each ≈ 1120px, which overflows the 800px window height. The TUNING tab frame wraps its content in a scrollable canvas (`tk.Canvas` + `tk.Scrollbar`) so all graphs are reachable without resizing the window. The existing Sensors tab is unaffected.

### Legend

Standard legend row below each group: coloured `━` + label, matching the Sensors tab pattern.

---

## Section 3: Motors Tab — Fix + Time-series Graph

### Root cause of existing bug

The current motor test sends `MANUAL_CONTROL` (msg 69), which routes through the full flight controller pipeline (RC → PID → mixer). It does not bypass to raw motor outputs. The result is that motor outputs are driven by whatever the FC flight loop computes, not by the test sliders.

### Fix: per-motor direct control via `MSP_SET_MOTOR`

`MSP_SET_MOTOR` (cmd 214) already exists in the FC. It writes directly to `state.output.disarmed[i]`, which `Mixer.cpp` uses as the motor output when the FC is **disarmed**. This is the correct path for motor testing — same as Betaflight Configurator.

**Flow:**
1. FC must be disarmed (enforced by UI)
2. User checks "Propellers removed"
3. User enables "Motor test"
4. Per-motor sliders become active (range 1000–2000 µs)
5. Any slider change sends `MSP_SET_MOTOR` with all 8 values (unused channels = 1000)
6. On disable: send `MSP_SET_MOTOR` with all channels = 1000 to reset

**New MSP constant in dashboard:**
```python
MSP_SET_MOTOR = 214
```

**MSP encoder:**
```python
def enc_msp_set_motor(us_list):
    # 8 x uint16, little-endian; unused channels = 1000
    vals = (us_list + [1000] * 8)[:8]
    return struct.pack('<8H', *vals)
```

### Replace Master+bias panel

Remove the existing Master slider + 4 bias sliders + `MANUAL_CONTROL` send logic.

Replace with:
- "I confirm propellers are removed" checkbox (unchanged)
- "Enable motor test (FC must be DISARMED)" checkbox — state-checked against `self.armed` on toggle; if armed, show warning and revert. Also auto-disables (and sends reset MSP_SET_MOTOR) if the FC arms while the test is active — checked each refresh tick in `_upd_motors()`.
- "All motors" convenience slider (1000–2000 µs) — moves all 4 per-motor sliders together
- 4 independent per-motor sliders: M0, M1, M2, M3 (1000–2000 µs each)
- "Reset all to 1000" button

### Add motor output time-series graph

A `RollingGraph` with 4 lines placed at the top of the Motors tab, above the existing diagram and bars:

- M0 `GR` red, M1 `GG` green, M2 `GB` blue, M3 `#f59e0b` orange
- Y-range: 0..1 (normalized from `mot_norm[]`, shifted from −1..1 → 0..1 for display)
- Width: `GRAPH_W`, height: `GRAPH_H`
- Updated in `_upd_motors()` — push all 4 `mot_norm` values each refresh tick

---

## Files Changed

### FC firmware
- `lib/Espfc/src/ModelState.h` — add `lastPidTelemetryUs` to `MavlinkState`
- `lib/Espfc/src/Mavlink/MavlinkManager.h` — add `PID_TELEMETRY_INTERVAL_US` constant
- `lib/Espfc/src/Mavlink/MavlinkManager.cpp` — add telemetry block in `publish()`

### Dashboard
- `sitl_dashboard.py` — all dashboard changes in one file:
  - New state fields for TUNING data
  - Extended `_on_mav()` for new NVF names
  - New `_build_tuning()` and `_upd_tuning()` methods
  - Motor graph in `_build_motors()`
  - Replaced motor test panel in `_build_motors()` / `_upd_motors()`
  - `MSP_SET_MOTOR = 214` constant and encoder
  - Tab list updated to include `"TUNING"`

---

## Out of Scope

- Logging / replay of flight data
- Frequency-domain analysis (FFT / Bode plots)
- Yaw angle setpoint graph (yaw operates in rate mode only; no angle setpoint)
- Gyro / accel / baro graphs (already in SENSORS tab, unchanged)
