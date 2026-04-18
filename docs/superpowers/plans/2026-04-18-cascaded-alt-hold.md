# Cascaded Altitude Hold Controller Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the broken single-loop altitude hold with a cascaded two-loop controller (outer 10 Hz position→velocity, inner main-loop velocity→throttle) that fixes three root-cause bugs: wrong throttle baseline, over-fast I-term accumulation, and no velocity feedback.

**Architecture:** New `AltController` class in `lib/Espfc/src/Control/` reads gain fields stored in `BaroState` (so `MavlinkManager` can set them via `Model&` without needing a new reference). `Controller::altHoldLoop()` is rewritten to delegate to `AltController`. MAVLink params 14–17 are remapped to raw float gains; `FC_ALT_EN` shifts to index 18 (`PARAM_COUNT` 18→19).

**Tech Stack:** C++17 (FC firmware), CMake build (`cmake --build build -j`), ArduinoFake for `micros()` in SITL. New `.cpp` files are auto-discovered by `GLOB_RECURSE` — no CMakeLists change needed.

---

## File Map

| File | Change |
|---|---|
| `lib/Espfc/src/ModelState.h` | Add 4 gain fields to `BaroState` after `altHoldThrottle` |
| `lib/Espfc/src/Control/AltController.h` | New — class declaration |
| `lib/Espfc/src/Control/AltController.cpp` | New — `init()`, `update()`, `getThrottleDelta()`, `getDt()` |
| `lib/Espfc/src/Control/Controller.h` | Add `#include`, `_altController` member, update constructor init-list |
| `lib/Espfc/src/Control/Controller.cpp` | Replace `altHoldLoop()` body; drop `auto& pid = outerPid[AXIS_THRUST]` |
| `lib/Espfc/src/Mavlink/MavlinkManager.cpp` | `PARAM_COUNT` 18→19; remap names/SET/GET for indices 14–18 |

---

## Task 1: Add gain fields to `BaroState` and create `AltController`

**Files:**
- Modify: `lib/Espfc/src/ModelState.h` (line ~321, after `altHoldThrottle`)
- Create: `lib/Espfc/src/Control/AltController.h`
- Create: `lib/Espfc/src/Control/AltController.cpp`

### Step 1: Add 4 gain fields to `BaroState`

Open `lib/Espfc/src/ModelState.h`. Find (around line 321):

```cpp
  float altHoldThrottle = 0.5f;

  // vertical velocity estimator
```

Replace with:

```cpp
  float altHoldThrottle = 0.5f;

  // cascaded alt hold gains — written by MavlinkManager PARAM_SET, read by AltController
  float altKp   = 0.8f;    // outer P: altitude error [m] → vz setpoint [m/s]
  float altKpVz = 0.3f;    // inner P: velocity error [m/s] → throttle delta
  float altKiVz = 0.05f;   // inner I
  float altKdVz = 0.1f;    // inner D

  // vertical velocity estimator
```

### Step 2: Create `AltController.h`

Create `lib/Espfc/src/Control/AltController.h` with this exact content:

```cpp
#pragma once

#include "Model.h"

namespace Espfc {

namespace Control {

class AltController
{
public:
  explicit AltController(Model& model);

  // Reset integrator, prevErr, vzSp. Call on arm, enable, or disable.
  void init();

  // Run both control loops. Call every main loop tick from altHoldLoop().
  // altTarget: desired altitude in metres (baro-frame, adjusted by stick).
  void update(float altTarget);

  // Throttle correction output. Range [-0.4, +0.4]. Add to 0.5f for final throttle.
  float getThrottleDelta() const;

  // Inner loop dt = 1 / loopTimer.rate. Used by altHoldLoop() for stick rate integration.
  float getDt() const;

private:
  Model&   _model;
  float    _vzSp;           // current velocity setpoint [m/s]
  float    _integral;       // accumulated I-term
  float    _prevErr;        // previous velocity error for D-term
  float    _throttleDelta;  // last computed throttle correction
  uint32_t _lastOuterUs;    // timestamp of last outer loop execution
  float    _dt;             // 1 / loopTimer.rate, set in init()
};

}

}
```

### Step 3: Create `AltController.cpp`

Create `lib/Espfc/src/Control/AltController.cpp` with this exact content:

```cpp
#include "Control/AltController.h"
#include "Utils/Math.hpp"

namespace Espfc {

namespace Control {

AltController::AltController(Model& model)
  : _model(model)
  , _vzSp(0.f)
  , _integral(0.f)
  , _prevErr(0.f)
  , _throttleDelta(0.f)
  , _lastOuterUs(0)
  , _dt(0.001f)
{}

void AltController::init()
{
  _vzSp          = 0.f;
  _integral      = 0.f;
  _prevErr       = 0.f;
  _throttleDelta = 0.f;
  _lastOuterUs   = 0;
  _dt = _model.state.loopTimer.rate > 0u
          ? 1.0f / static_cast<float>(_model.state.loopTimer.rate)
          : 0.001f;
}

void AltController::update(float altTarget)
{
  const auto& baro = _model.state.baro;
  const uint32_t now = micros();

  // Outer loop: ~10 Hz, altitude error → velocity setpoint
  // Gate on bias convergence (altitudeBiasSamples == 0) and 100 ms interval.
  if(baro.altitudeBiasSamples == 0 && (now - _lastOuterUs) >= 100000u)
  {
    _vzSp = baro.altKp * (altTarget - baro.altitudeFiltered);
    _vzSp = Utils::clamp(_vzSp, -2.0f, 2.0f);
    _lastOuterUs = now;
  }

  // Inner loop: every tick, velocity error → throttle delta
  const float err   = _vzSp - baro.vzEst;
  const float pTerm = baro.altKpVz * err;
  const float dTerm = baro.altKdVz * (err - _prevErr) / _dt;

  // Anti-windup: freeze integrator when output magnitude would exceed 0.9
  const float outputPreClamp = pTerm + _integral + dTerm;
  if(fabsf(outputPreClamp) <= 0.9f)
  {
    _integral += baro.altKiVz * err * _dt;
  }

  _throttleDelta = Utils::clamp(pTerm + _integral + dTerm, -0.4f, 0.4f);
  _prevErr = err;
}

float AltController::getThrottleDelta() const
{
  return _throttleDelta;
}

float AltController::getDt() const
{
  return _dt;
}

}

}
```

### Step 4: Build

```bash
cmake --build build -j
```

Expected: clean build, `build/espfc_sitl` produced. No new errors or warnings. The new `.cpp` is picked up automatically by `GLOB_RECURSE`.

### Step 5: Commit

```bash
git add lib/Espfc/src/ModelState.h \
        lib/Espfc/src/Control/AltController.h \
        lib/Espfc/src/Control/AltController.cpp
git commit -m "feat(alt-hold): add AltController class and gain fields in BaroState"
```

---

## Task 2: Wire `AltController` into `Controller`

**Files:**
- Modify: `lib/Espfc/src/Control/Controller.h`
- Modify: `lib/Espfc/src/Control/Controller.cpp`

**Context about existing code:**

`Controller.h` currently has no `AltController` include or member:
```cpp
#pragma once

#include "Model.h"
#include "Control/Rates.h"

namespace Espfc {

namespace Control {

class Controller
{
  public:
    Controller(Model& model);
    ...
  private:
    Model& _model;
    Rates _rates;
    Utils::Filter _speedFilter;
};
```

`Controller.cpp` currently has:
```cpp
Controller::Controller(Model& model): _model(model) {}
```

And `altHoldLoop()` (lines 144–196) uses `outerPid[AXIS_THRUST]` for the correction and captures stick position into `altHoldThrottle`.

### Step 1: Update `Controller.h`

Open `lib/Espfc/src/Control/Controller.h`. Replace the entire file with:

```cpp
#pragma once

#include "Model.h"
#include "Control/Rates.h"
#include "Control/AltController.h"

namespace Espfc {

namespace Control {

class Controller
{
  public:
    Controller(Model& model);
    int begin();
    int update();

    void outerLoopRobot();
    void innerLoopRobot();
    void outerLoop();
    void altHoldLoop();
    void innerLoop();

    inline float getTpaFactor() const;
    inline void resetIterm();
    float calculateSetpointRate(int axis, float input);

  private:
    Model& _model;
    Rates _rates;
    Utils::Filter _speedFilter;
    AltController _altController;
};

}

}
```

### Step 2: Update `Controller.cpp` constructor

Open `lib/Espfc/src/Control/Controller.cpp`. Find:

```cpp
Controller::Controller(Model& model): _model(model) {}
```

Replace with:

```cpp
Controller::Controller(Model& model): _model(model), _altController(model) {}
```

### Step 3: Replace `altHoldLoop()`

In `lib/Espfc/src/Control/Controller.cpp`, find the entire `altHoldLoop()` body (lines 144–196):

```cpp
void FAST_CODE_ATTR Controller::altHoldLoop()
{
  if(!_model.state.baro.present) return;

  auto& baro = _model.state.baro;
  auto& pid  = _model.state.outerPid[AXIS_THRUST];

  // Clear stale hold state whenever disarmed so re-arm always gets a fresh init.
  if(!_model.isModeActive(MODE_ARMED))
  {
    if(baro.altHoldInit)
    {
      baro.altHoldInit = false;
      pid.iTerm = 0.f;
    }
    return;
  }

  if(!baro.altHoldEnabled)
  {
    if(baro.altHoldInit)
    {
      baro.altHoldInit = false;
      pid.iTerm = 0.f;
    }
    return;
  }

  if(!baro.altHoldInit)
  {
    baro.altHoldTarget   = baro.altitudeFiltered;
    baro.altHoldThrottle = Utils::clamp(_model.state.input.ch[AXIS_THRUST], 0.f, 1.f);
    baro.altHoldInit     = true;
    pid.iTerm            = 0.f;
    pid.prevMeasurement  = baro.altitudeFiltered; // prevent D-term spike on first update
  }

  const float stick = _model.state.input.ch[AXIS_THRUST] - 0.5f;
  constexpr float DEADBAND  = 0.05f;
  constexpr float MAX_CLIMB = 2.0f; // m/s
  if(fabsf(stick) > DEADBAND)
  {
    const float sign = stick > 0.f ? 1.f : -1.f;
    const float rate = (fabsf(stick) - DEADBAND) / (0.5f - DEADBAND) * MAX_CLIMB * sign;
    baro.altHoldTarget += rate * _model.state.outerPid[AXIS_THRUST].dt;
    baro.altHoldTarget  = Utils::clamp(baro.altHoldTarget, 0.f, 50.f);
  }

  const float correction = _model.state.outerPid[AXIS_THRUST].update(
      baro.altHoldTarget, baro.altitudeFiltered);
  _model.state.setpoint.rate[AXIS_THRUST] = Utils::clamp(
      baro.altHoldThrottle + correction, 0.f, 1.f);
}
```

Replace with:

```cpp
void FAST_CODE_ATTR Controller::altHoldLoop()
{
  if(!_model.state.baro.present) return;

  auto& baro = _model.state.baro;

  // Reset on disarm.
  if(!_model.isModeActive(MODE_ARMED))
  {
    if(baro.altHoldInit)
    {
      baro.altHoldInit = false;
      _altController.init();
    }
    return;
  }

  // Reset when alt hold is disabled.
  if(!baro.altHoldEnabled)
  {
    if(baro.altHoldInit)
    {
      baro.altHoldInit = false;
      _altController.init();
    }
    return;
  }

  // First tick after enable: latch target to current altitude and reset controller state.
  if(!baro.altHoldInit)
  {
    baro.altHoldTarget = baro.altitudeFiltered;
    baro.altHoldInit   = true;
    _altController.init();
  }

  // Stick outside deadband adjusts the altitude target.
  const float stick = _model.state.input.ch[AXIS_THRUST] - 0.5f;
  constexpr float DEADBAND  = 0.05f;
  constexpr float MAX_CLIMB = 2.0f; // m/s
  if(fabsf(stick) > DEADBAND)
  {
    const float sign = stick > 0.f ? 1.f : -1.f;
    const float rate = (fabsf(stick) - DEADBAND) / (0.5f - DEADBAND) * MAX_CLIMB * sign;
    baro.altHoldTarget += rate * _altController.getDt();
    baro.altHoldTarget  = Utils::clamp(baro.altHoldTarget, 0.f, 50.f);
  }

  _altController.update(baro.altHoldTarget);
  // Throttle baseline is 0.5 (stick centre). The I-term integrates to find hover throttle.
  _model.state.setpoint.rate[AXIS_THRUST] =
      Utils::clamp(0.5f + _altController.getThrottleDelta(), 0.f, 1.f);
}
```

### Step 4: Build

```bash
cmake --build build -j
```

Expected: clean build. No references to `outerPid[AXIS_THRUST]` remain in `altHoldLoop()`.

### Step 5: Commit

```bash
git add lib/Espfc/src/Control/Controller.h \
        lib/Espfc/src/Control/Controller.cpp
git commit -m "feat(alt-hold): wire AltController into Controller, replace altHoldLoop"
```

---

## Task 3: Remap MAVLink params and smoke test

**Files:**
- Modify: `lib/Espfc/src/Mavlink/MavlinkManager.cpp`

**Context about existing code:**

`MavlinkManager.cpp` top of file (lines 11–37):
```cpp
constexpr size_t PARAM_COUNT = 18;

const char * paramNameByIndex(uint16_t index)
{
  switch(index)
  {
    ...
    case 14: return "FC_ALT_P";
    case 15: return "FC_ALT_I";
    case 16: return "FC_ALT_D";
    case 17: return "FC_ALT_EN";
    default: return nullptr;
  }
}
```

PARAM_SET handler (lines 265–279):
```cpp
    case 14:
      _model.config.pid[FC_PID_ALT].P = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      _model.state.outerPid[AXIS_THRUST].Kp = (float)_model.config.pid[FC_PID_ALT].P * ALT_PTERM_SCALE;
      break;
    case 15:
      _model.config.pid[FC_PID_ALT].I = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      _model.state.outerPid[AXIS_THRUST].Ki = (float)_model.config.pid[FC_PID_ALT].I * ALT_ITERM_SCALE;
      break;
    case 16:
      _model.config.pid[FC_PID_ALT].D = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      _model.state.outerPid[AXIS_THRUST].Kd = (float)_model.config.pid[FC_PID_ALT].D * ALT_DTERM_SCALE;
      break;
    case 17:
      _model.state.baro.altHoldEnabled = (msg.paramValue >= 0.5f);
      break;
```

PARAM_GET handler (lines 688–699):
```cpp
    case 14:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ALT].P);
      return true;
    case 15:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ALT].I);
      return true;
    case 16:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ALT].D);
      return true;
    case 17:
      out.paramValue = _model.state.baro.altHoldEnabled ? 1.f : 0.f;
      return true;
```

### Step 1: Update `PARAM_COUNT` and `paramNameByIndex`

Find:
```cpp
constexpr size_t PARAM_COUNT = 18;
```
Replace with:
```cpp
constexpr size_t PARAM_COUNT = 19;
```

Find:
```cpp
    case 14: return "FC_ALT_P";
    case 15: return "FC_ALT_I";
    case 16: return "FC_ALT_D";
    case 17: return "FC_ALT_EN";
```
Replace with:
```cpp
    case 14: return "ALT_KP";
    case 15: return "ALT_KP_VZ";
    case 16: return "ALT_KI_VZ";
    case 17: return "ALT_KD_VZ";
    case 18: return "FC_ALT_EN";
```

### Step 2: Update the PARAM_SET handler

Find:
```cpp
    case 14:
      _model.config.pid[FC_PID_ALT].P = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      _model.state.outerPid[AXIS_THRUST].Kp = (float)_model.config.pid[FC_PID_ALT].P * ALT_PTERM_SCALE;
      break;
    case 15:
      _model.config.pid[FC_PID_ALT].I = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      _model.state.outerPid[AXIS_THRUST].Ki = (float)_model.config.pid[FC_PID_ALT].I * ALT_ITERM_SCALE;
      break;
    case 16:
      _model.config.pid[FC_PID_ALT].D = Utils::clamp(lrintf(msg.paramValue), 0l, 1000l);
      _model.state.outerPid[AXIS_THRUST].Kd = (float)_model.config.pid[FC_PID_ALT].D * ALT_DTERM_SCALE;
      break;
    case 17:
      _model.state.baro.altHoldEnabled = (msg.paramValue >= 0.5f);
      break;
```

Replace with:
```cpp
    case 14:
      _model.state.baro.altKp = msg.paramValue;
      break;
    case 15:
      _model.state.baro.altKpVz = msg.paramValue;
      break;
    case 16:
      _model.state.baro.altKiVz = msg.paramValue;
      break;
    case 17:
      _model.state.baro.altKdVz = msg.paramValue;
      break;
    case 18:
      _model.state.baro.altHoldEnabled = (msg.paramValue >= 0.5f);
      break;
```

### Step 3: Update the PARAM_GET handler

Find:
```cpp
    case 14:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ALT].P);
      return true;
    case 15:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ALT].I);
      return true;
    case 16:
      out.paramValue = static_cast<float>(_model.config.pid[FC_PID_ALT].D);
      return true;
    case 17:
      out.paramValue = _model.state.baro.altHoldEnabled ? 1.f : 0.f;
      return true;
```

Replace with:
```cpp
    case 14:
      out.paramValue = _model.state.baro.altKp;
      return true;
    case 15:
      out.paramValue = _model.state.baro.altKpVz;
      return true;
    case 16:
      out.paramValue = _model.state.baro.altKiVz;
      return true;
    case 17:
      out.paramValue = _model.state.baro.altKdVz;
      return true;
    case 18:
      out.paramValue = _model.state.baro.altHoldEnabled ? 1.f : 0.f;
      return true;
```

### Step 4: Build

```bash
cmake --build build -j
```

Expected: clean build, no new warnings.

### Step 5: Smoke test — verify params and alt hold

In one terminal, start the SITL binary:
```bash
./build/espfc_sitl
```

In a second terminal, run the MAVLink param sniffer (waits 6 seconds):
```python
python3 - <<'EOF'
import socket, struct, time

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 14550))
sock.setblocking(False)
start = time.monotonic()
params = {}

while time.monotonic() - start < 6:
    try:
        data, _ = sock.recvfrom(4096)
        for i, b in enumerate(data):
            if b == 0xFD and i + 10 < len(data):
                mid = data[i+7] | (data[i+8] << 8) | (data[i+9] << 16)
                if mid == 22:  # PARAM_VALUE
                    plen = data[i+1]
                    payload = data[i+10:i+10+plen]
                    if len(payload) >= 25:
                        val  = struct.unpack_from('<f', payload, 0)[0]
                        name = payload[4:20].rstrip(b'\x00').decode(errors='replace')
                        if name not in params:
                            params[name] = val
    except BlockingIOError:
        time.sleep(0.01)

for k in sorted(params):
    print(f"  {k} = {params[k]}")
EOF
```

Expected output includes:
```
  ALT_KP = 0.800000011920929
  ALT_KD_VZ = 0.10000000149011612
  ALT_KI_VZ = 0.05000000074505806
  ALT_KP_VZ = 0.30000001192092896
  FC_ALT_EN = 0.0
```

`FC_ALT_P`, `FC_ALT_I`, `FC_ALT_D` must NOT appear in the output.

### Step 6: Commit

```bash
git add lib/Espfc/src/Mavlink/MavlinkManager.cpp
git commit -m "feat(mavlink): remap alt hold params to raw float gains ALT_KP/KP_VZ/KI_VZ/KD_VZ"
```

---

## Self-Review

**Spec coverage:**
- ✅ Outer loop 10 Hz, `vz_sp = kpAlt * (altTarget - altitudeFiltered)`, clamped ±2 m/s — Task 1 `AltController::update()`
- ✅ Inner loop main-loop rate, PID on `vzSp - vzEst`, anti-windup at ±0.9 — Task 1 `AltController::update()`
- ✅ Default gains `kpAlt=0.8, kpVz=0.3, kiVz=0.05, kdVz=0.1` — Task 1 `BaroState` field defaults
- ✅ Throttle baseline `0.5f`, I-term finds hover throttle — Task 2 `altHoldLoop()`
- ✅ `_altController.init()` on arm/enable/disable — Task 2 `altHoldLoop()`
- ✅ MAVLink params `ALT_KP, ALT_KP_VZ, ALT_KI_VZ, ALT_KD_VZ, FC_ALT_EN` — Task 3
- ✅ `PARAM_COUNT` 18→19 — Task 3
- ✅ Old betaflight integer-encoded cases 14–16 removed from SET and GET — Task 3

**Placeholder scan:** None found. All code blocks are complete.

**Type consistency:**
- `_model.state.baro.altKp` (`float`) — defined Task 1, read Task 1 (`AltController::update`), written Task 3 (MAVLink SET). ✅
- `_altController` (`AltController`) — declared Task 2 (`Controller.h`), constructed Task 2 (`Controller.cpp`), called Task 2 (`altHoldLoop`). ✅
- `_altController.getDt()` — declared and implemented Task 1, called Task 2. ✅
- `baro.vzEst` (`float`) — defined in previous feature, read in `AltController::update()`. ✅
- `baro.altitudeFiltered` (`float`) — existing field, read in `AltController::update()`. ✅
- `baro.altitudeBiasSamples` (`int32_t`) — existing field, checked in outer loop gate. ✅
