# Cascaded Altitude Hold Controller — Design Spec

**Date:** 2026-04-18
**Status:** Approved

---

## Goal

Replace the existing single-loop altitude hold with a cascaded two-loop controller that fixes three root-cause bugs: wrong throttle baseline capture, I-term accumulating 50× too fast, and no velocity feedback.

---

## Bug Summary (existing `altHoldLoop()`)

| # | Bug | Symptom |
|---|---|---|
| 1 | `altHoldThrottle` = stick position at enable time | Drone ascends indefinitely if stick > hover throttle at enable |
| 2 | `outerPid` runs at main-loop rate (1000 Hz) on a signal updated at baro rate (~20 Hz) | I-term saturates in milliseconds; D-term is zero between baro ticks |
| 3 | No velocity feedback — corrects position error directly | Overshoot and oscillation; no damping |

---

## Architecture

### New files

| File | Responsibility |
|---|---|
| `lib/Espfc/src/Control/AltController.h` | Class declaration, public gain fields |
| `lib/Espfc/src/Control/AltController.cpp` | `init()`, `update()`, `getThrottleDelta()` |

### Modified files

| File | Change |
|---|---|
| `lib/Espfc/src/Control/Controller.h` | Add `AltController _altController` member |
| `lib/Espfc/src/Control/Controller.cpp` | Replace `altHoldLoop()` body; remove `outerPid[AXIS_THRUST]` usage |
| `lib/Espfc/src/Mavlink/MavlinkManager.cpp` | Remap params 14–17 to raw float gains; shift `FC_ALT_EN` to index 18; `PARAM_COUNT` 18 → 19 |

`outerPid[AXIS_THRUST]`, `config.pid[FC_PID_ALT]`, and the `ALT_*TERM_SCALE` constants are left in place but become dead code. MSP_PID/MSP_SET_PID continue to compile and run; they write to orphaned config slots with no flight effect.

---

## Control Design

### Outer loop — 10 Hz, position → velocity setpoint

Runs inside `AltController::update()` when `(micros() - _lastOuterUs) >= 100 000` µs AND `baro.altitudeBiasSamples == 0` (bias converged):

```
vzSp = kpAlt * (altTarget - baro.altitudeFiltered)
vzSp = clamp(vzSp, -2.0, +2.0)          // m/s
_lastOuterUs = micros()
```

`baro.altitudeFiltered` is the 2 Hz IIR-filtered bias-corrected altitude. Slowness is intentional here — the outer loop only needs a steady altitude reference, not a fast one.

### Inner loop — main loop rate (~1000 Hz in SITL), velocity → throttle delta

Runs every call to `update()`:

```
dt   = 1.0f / baro.loopRate          // loopTimer.rate passed at init()
err  = vzSp - baro.vzEst

P    = kpVz * err
I   += kiVz * err * dt               // frozen when |throttleDelta| > 0.9 (anti-windup)
D    = kdVz * (err - prevErr) / dt

throttleDelta = clamp(P + I + D, -0.4, +0.4)
prevErr = err
```

`baro.vzEst` is the complementary-filter vertical velocity estimate added in the previous feature.

### Throttle output (in `altHoldLoop()`)

```
setpoint.rate[AXIS_THRUST] = clamp(0.5f + _altController.getThrottleDelta(), 0.0f, 1.0f)
```

Baseline is `0.5f` (stick center), not the captured stick position. The I-term integrates to find the actual hover throttle. `altHoldThrottle` field is no longer written or read.

### Default gains

| Param | Value | Meaning |
|---|---|---|
| `kpAlt` | 0.8 | Altitude error [m] → vz setpoint [m/s] |
| `kpVz` | 0.3 | Velocity error [m/s] → throttle |
| `kiVz` | 0.05 | Integral |
| `kdVz` | 0.1 | Derivative |

---

## `AltController` Interface

```cpp
class AltController {
public:
    AltController(Model& model);

    // Called when alt hold is enabled or drone re-arms. Resets integral, prevErr, vzSp.
    void init();

    // Called every main loop tick from altHoldLoop().
    // altTarget: desired altitude in metres (baro-relative, set by altHoldLoop stick logic).
    void update(float altTarget);

    // Returns the last computed throttle delta. Range [-0.4, +0.4].
    float getThrottleDelta() const;

    // Returns inner loop dt (1 / loopTimer.rate). Used by altHoldLoop() for stick rate integration.
    float getDt() const;

    // Gains — written directly by MAVLink PARAM_SET handler.
    float kpAlt = 0.8f;
    float kpVz  = 0.3f;
    float kiVz  = 0.05f;
    float kdVz  = 0.1f;

private:
    Model&   _model;
    float    _vzSp;
    float    _integral;
    float    _prevErr;
    float    _throttleDelta;
    uint32_t _lastOuterUs;
    float    _dt;            // 1 / loopTimer.rate, set in init()
};
```

---

## MAVLink Parameter Table

| Index | Old name | New name | Type | Meaning |
|---|---|---|---|---|
| 0–13 | unchanged | unchanged | — | — |
| 14 | `FC_ALT_P` | `ALT_KP` | float | `kpAlt` (outer P) |
| 15 | `FC_ALT_I` | `ALT_KP_VZ` | float | `kpVz` (inner P) |
| 16 | `FC_ALT_D` | `ALT_KI_VZ` | float | `kiVz` (inner I) |
| 17 | `FC_ALT_EN` | `ALT_KD_VZ` | float | `kdVz` (inner D) |
| 18 | *(new)* | `FC_ALT_EN` | float | `baro.altHoldEnabled` (0/1) |

`PARAM_COUNT`: 18 → 19.

PARAM_SET writes the float value directly to the corresponding `AltController` gain field. No integer encoding or scale factors.

PARAM_GET returns the current float value of the gain field.

---

## `altHoldLoop()` Replacement (Controller.cpp)

```cpp
void Controller::altHoldLoop()
{
  if(!_model.state.baro.present) return;

  auto& baro = _model.state.baro;

  // Reset on disarm
  if(!_model.isModeActive(MODE_ARMED))
  {
    if(baro.altHoldInit)
    {
      baro.altHoldInit = false;
      _altController.init();
    }
    return;
  }

  // Reset when alt hold disabled
  if(!baro.altHoldEnabled)
  {
    if(baro.altHoldInit)
    {
      baro.altHoldInit = false;
      _altController.init();
    }
    return;
  }

  // First tick after enable: latch target to current altitude
  if(!baro.altHoldInit)
  {
    baro.altHoldTarget = baro.altitudeFiltered;
    baro.altHoldInit   = true;
    _altController.init();
  }

  // Stick adjusts target altitude
  const float stick = _model.state.input.ch[AXIS_THRUST] - 0.5f;
  constexpr float DEADBAND  = 0.05f;
  constexpr float MAX_CLIMB = 2.0f;
  if(fabsf(stick) > DEADBAND)
  {
    const float sign = stick > 0.f ? 1.f : -1.f;
    const float rate = (fabsf(stick) - DEADBAND) / (0.5f - DEADBAND) * MAX_CLIMB * sign;
    baro.altHoldTarget += rate * _altController.getDt();
    baro.altHoldTarget  = Utils::clamp(baro.altHoldTarget, 0.f, 50.f);
  }

  _altController.update(baro.altHoldTarget);
  _model.state.setpoint.rate[AXIS_THRUST] =
      Utils::clamp(0.5f + _altController.getThrottleDelta(), 0.f, 1.f);
}
```

`getDt()` returns `_dt` (= `1 / loopTimer.rate`) for the stick rate integration, replacing the old `outerPid[AXIS_THRUST].dt`.

---

## What Is Not Changed

- `baro.altHoldTarget` — still updated by stick logic in `altHoldLoop()`
- `baro.altHoldEnabled` — still set by MAVLink param `FC_ALT_EN`
- `baro.altHoldInit` — still used as the enable/init gate
- `baro.altHoldThrottle` — field stays in `BaroState` (not removed to avoid struct churn), just never written or read
- `vzEst` complementary filter — unchanged
- `altitudeFiltered` IIR filter — unchanged (intentionally slow; correct for outer loop input)
- All other PIDs and control paths — untouched

---

## Testing

Build: `cmake --build build -j` — expect clean, no new warnings.

Smoke test (SITL):
1. Start full SITL stack (`bash sim/launch_all.sh`)
2. Arm and hover manually to ~3 m
3. Send MAVLink `PARAM_SET FC_ALT_EN = 1.0`
4. Dashboard `ALT_TARGET` should show ~3 m (not 0)
5. Drone should hold altitude ± ~0.5 m; no monotonic ascent
6. Send `PARAM_SET ALT_KP = 1.2` — observe tighter hold without reboot
