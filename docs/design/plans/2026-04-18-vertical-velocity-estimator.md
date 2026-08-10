# Vertical Velocity Estimator Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a complementary-filter vertical velocity estimate (`vzEst`, m/s, positive = upward) to the FC baro sensor pipeline, and emit it via MAVLink `NAMED_VALUE_FLOAT` as `"VZ_EST"` at 10 Hz.

**Architecture:** `BaroSensor::updateAltitude()` already computes `altitudeFiltered` at each baro tick. We extend it to differentiate `altitudeFiltered` for `vz_baro`, rotate body-frame `accel.adc` through the attitude quaternion and subtract gravity for `az_world`, then fuse the two into `vzEst` via a complementary filter (α=0.02). The result is stored in `BaroState` and emitted inside the existing baro MAVLink block alongside `BARO_RAW_M`, `BARO_FILT`, and `ALT_TARGET`. No new files are needed.

**Tech Stack:** C++17 (FC firmware), MAVLink v2 UDP, CMake build (`cmake --build build -j`).

---

## File Map

| File | Change |
|---|---|
| `lib/Espfc/src/ModelState.h` | Add `vzEst` and `altitudePrev` fields to `BaroState` |
| `lib/Espfc/src/Sensor/BaroSensor.cpp` | Compute `vzEst` at the end of `updateAltitude()` |
| `lib/Espfc/src/Mavlink/MavlinkManager.cpp` | Emit `VZ_EST` inside the existing baro telemetry block |

---

## Task 1: Add state fields to `BaroState`

**Files:**
- Modify: `lib/Espfc/src/ModelState.h` (line ~322, inside `BaroState`, after `altHoldThrottle`)

- [ ] **Step 1: Add the two new fields**

Open `lib/Espfc/src/ModelState.h`. Find `struct BaroState` (line 300). Locate the last existing field:

```cpp
  float altHoldThrottle = 0.5f;
```

Add immediately after it, before the closing `};`:

```cpp
  // vertical velocity estimator
  float vzEst       = 0.f;  // complementary-filter estimate, m/s (positive = upward)
  float altitudePrev = 0.f; // previous altitudeFiltered for baro dv/dt
```

The result should look like:

```cpp
  float altHoldThrottle = 0.5f;

  // vertical velocity estimator
  float vzEst       = 0.f;  // complementary-filter estimate, m/s (positive = upward)
  float altitudePrev = 0.f; // previous altitudeFiltered for baro dv/dt
};
```

- [ ] **Step 2: Build to verify no compile errors**

```bash
cmake --build build -j
```

Expected: clean build, `build/espfc_sitl` produced. No new warnings.

- [ ] **Step 3: Commit**

```bash
git add lib/Espfc/src/ModelState.h
git commit -m "feat(baro): add vzEst and altitudePrev state fields to BaroState"
```

---

## Task 2: Compute `vzEst` in `updateAltitude()`

**Files:**
- Modify: `lib/Espfc/src/Sensor/BaroSensor.cpp` (line ~120, after `altitudeFiltered` is set)

**Key facts about the signals:**

- `_model.state.baro.altitudeFiltered` — 2 Hz IIR-filtered bias-corrected altitude (m), just set on the line above the insertion point
- `_model.state.baro.rate` — baro update rate in Hz (set in `begin()`, typically 20–100); use this for `dt`
- `_model.state.accel.adc` — calibrated body-frame accel (`VectorFloat`, m/s²); gravity ≈ +9.81 m/s² on Z when level and stationary
- `_model.state.attitude.quaternion` — current attitude quaternion (produced by the fusion algorithm running in the same loop)
- `VectorFloat::getRotated(const Quaternion&)` — returns a new vector rotated by the quaternion (world frame); declared in `lib/AHRS/src/helper_3dmath.h`, already reachable via `Model.h → ModelState.h → helper_3dmath.h`
- `ACCEL_G = 9.80665f` — gravity constant, defined at `ModelState.h:133`

**The filter equation:**

```
dt       = 1 / baro.rate
vz_baro  = (altitudeFiltered - altitudePrev) / dt
accelWorld = accel.adc.getRotated(attitude.quaternion)
az_world   = accelWorld.z - ACCEL_G
vzEst    = 0.02 * vz_baro + 0.98 * (vzEst + az_world * dt)
altitudePrev = altitudeFiltered
```

- [ ] **Step 1: Insert the vzEst computation block**

Open `lib/Espfc/src/Sensor/BaroSensor.cpp`. Find `updateAltitude()` (line 110). The last two lines currently are:

```cpp
  _model.state.baro.altitude = _altitudeFilter.update(altitudeBiasCorrected);
  _model.state.baro.altitudeFiltered = _model.state.baro.altitudeIirFilter.update(altitudeBiasCorrected);
```

Add immediately after `altitudeFiltered` is set (after line 120):

```cpp
  // Vertical velocity estimate — complementary filter (α=0.02: mostly accel short-term, baro long-term)
  {
    constexpr float ALPHA_BARO = 0.02f;
    const float dt = _model.state.baro.rate > 0 ? 1.0f / _model.state.baro.rate : 0.01f;
    const float vz_baro = (_model.state.baro.altitudeFiltered - _model.state.baro.altitudePrev) / dt;
    const VectorFloat accelWorld = _model.state.accel.adc.getRotated(_model.state.attitude.quaternion);
    const float az_world = accelWorld.z - ACCEL_G;
    _model.state.baro.vzEst =
        ALPHA_BARO * vz_baro
        + (1.0f - ALPHA_BARO) * (_model.state.baro.vzEst + az_world * dt);
    _model.state.baro.altitudePrev = _model.state.baro.altitudeFiltered;
  }
```

The complete `updateAltitude()` should then read:

```cpp
void BaroSensor::updateAltitude()
{
  _model.state.baro.altitudeRaw = Utils::toAltitude(_model.state.baro.pressure);
  if(_model.state.baro.altitudeBiasSamples > 0)
  {
    _model.state.baro.altitudeBiasSamples--;
    _model.state.baro.altitudeBias += (_model.state.baro.altitudeRaw - _model.state.baro.altitudeBias) * (5.0f / _model.state.baro.rate);
  }
  const float altitudeBiasCorrected = _model.state.baro.altitudeRaw - _model.state.baro.altitudeBias;
  _model.state.baro.altitude = _altitudeFilter.update(altitudeBiasCorrected);
  _model.state.baro.altitudeFiltered = _model.state.baro.altitudeIirFilter.update(altitudeBiasCorrected);

  // Vertical velocity estimate — complementary filter (α=0.02: mostly accel short-term, baro long-term)
  {
    constexpr float ALPHA_BARO = 0.02f;
    const float dt = _model.state.baro.rate > 0 ? 1.0f / _model.state.baro.rate : 0.01f;
    const float vz_baro = (_model.state.baro.altitudeFiltered - _model.state.baro.altitudePrev) / dt;
    const VectorFloat accelWorld = _model.state.accel.adc.getRotated(_model.state.attitude.quaternion);
    const float az_world = accelWorld.z - ACCEL_G;
    _model.state.baro.vzEst =
        ALPHA_BARO * vz_baro
        + (1.0f - ALPHA_BARO) * (_model.state.baro.vzEst + az_world * dt);
    _model.state.baro.altitudePrev = _model.state.baro.altitudeFiltered;
  }

  if(_model.config.debug.mode == DEBUG_BARO)
  {
    _model.state.debug[0] = lrintf((_model.state.baro.altitudeRaw - _model.state.baro.altitudeBias) * 100.f);
    _model.state.debug[1] = lrintf(_model.state.baro.pressureRaw * 0.1f);
    _model.state.debug[2] = lrintf(_model.state.baro.temperatureRaw * 100.f);
  }
}
```

- [ ] **Step 2: Build**

```bash
cmake --build build -j
```

Expected: clean build, no new errors or warnings.

- [ ] **Step 3: Commit**

```bash
git add lib/Espfc/src/Sensor/BaroSensor.cpp
git commit -m "feat(baro): compute vertical velocity estimate via complementary filter"
```

---

## Task 3: Emit `VZ_EST` via MAVLink

**Files:**
- Modify: `lib/Espfc/src/Mavlink/MavlinkManager.cpp` (line ~880, inside the existing baro telemetry block)

The baro block (lines 861–883) currently emits three signals: `BARO_RAW_M`, `BARO_FILT`, `ALT_TARGET`. The pattern for each is:

```cpp
    std::strncpy(nvf.name, "<NAME>", sizeof(nvf.name));
    nvf.value = <value>;
    frameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0) stream.write(frame, frameLen);
```

- [ ] **Step 1: Add `VZ_EST` as the fourth signal in the baro telemetry block**

Open `lib/Espfc/src/Mavlink/MavlinkManager.cpp`. Locate:

```cpp
    _model.state.mavlink.lastBaroTelemetryUs = now;
```

Insert immediately before that line:

```cpp
    std::strncpy(nvf.name, "VZ_EST", sizeof(nvf.name));
    nvf.value = _model.state.baro.vzEst;
    frameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0) stream.write(frame, frameLen);
```

The end of the baro block should now read:

```cpp
    std::strncpy(nvf.name, "ALT_TARGET", sizeof(nvf.name));
    nvf.value = _model.state.baro.altHoldEnabled ? _model.state.baro.altHoldTarget : _model.state.baro.altitudeFiltered;
    frameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0) stream.write(frame, frameLen);

    std::strncpy(nvf.name, "VZ_EST", sizeof(nvf.name));
    nvf.value = _model.state.baro.vzEst;
    frameLen = encodeNamedValueFloat(nvf, _model.state.mavlink.sysid, _model.state.mavlink.compid, ch.txSequence, frame, sizeof(frame));
    if(frameLen > 0) stream.write(frame, frameLen);

    _model.state.mavlink.lastBaroTelemetryUs = now;
```

- [ ] **Step 2: Build**

```bash
cmake --build build -j
```

Expected: clean build.

- [ ] **Step 3: Smoke test — verify `VZ_EST` appears on the wire**

In one terminal, start the SITL binary:

```bash
./build/espfc_sitl
```

In a second terminal, run the sniffer (waits 8 seconds for packets):

```bash
python3 - <<'EOF'
import socket, struct, time
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 14550))
sock.setblocking(False)
start = time.monotonic()
seen = set()
while time.monotonic() - start < 8:
    try:
        data, _ = sock.recvfrom(4096)
        for i, b in enumerate(data):
            if b == 0xFD and i + 10 < len(data):
                mid = data[i+7] | (data[i+8] << 8) | (data[i+9] << 16)
                if mid == 251:
                    plen = data[i+1]
                    payload = data[i+10:i+10+plen]
                    if len(payload) >= 18:
                        val  = struct.unpack_from('<f', payload, 4)[0]
                        name = payload[8:18].rstrip(b'\x00').decode(errors='replace')
                        if name not in seen:
                            seen.add(name)
                        if name == 'VZ_EST':
                            print(f"VZ_EST = {val:+.4f} m/s")
    except BlockingIOError:
        time.sleep(0.01)
print("All NVF names seen:", sorted(seen))
EOF
```

Expected output (no active HIL flight — drone static):
```
VZ_EST = +0.0000 m/s
VZ_EST = +0.0001 m/s
...
All NVF names seen: ['ALT_TARGET', 'BARO_FILT', 'BARO_RAW_M', 'VZ_EST', ...]
```

`VZ_EST` values near 0.0 are correct when the drone is stationary. The baro block is gated on `_model.state.baro.present`, which requires an active HIL connection (the bridge forwarding `HIL_SENSOR` packets). If nothing appears after 8 seconds, start the full SITL stack first (`bash sim/launch_all.sh`) so HIL data flows.

- [ ] **Step 4: Commit**

```bash
git add lib/Espfc/src/Mavlink/MavlinkManager.cpp
git commit -m "feat(mavlink): emit VZ_EST vertical velocity estimate at 10 Hz via NAMED_VALUE_FLOAT"
```

---

## Self-Review

**Spec coverage:**
- ✅ `vz_baro = (filtered_alt - prev_filtered_alt) / dt` — Task 2
- ✅ Complementary filter: `α * vz_baro + (1-α) * (vzEst + az_world * dt)` — Task 2
- ✅ `α ≈ 0.02` (constant `ALPHA_BARO`) — Task 2
- ✅ `az_body` = body-frame Z accel rotated to world frame minus gravity — Task 2
- ✅ `vzEst` positive = upward — Task 1 (field comment), Task 2 (world-frame Z is upward in NED-inverted: +Z up when drone is level and `accel.adc.z ≈ +ACCEL_G`)
- ✅ `VZ_EST` emitted via MAVLink `NAMED_VALUE_FLOAT` — Task 3

**Placeholder scan:** None found.

**Type consistency:**
- `_model.state.baro.vzEst` (`float`) — defined Task 1, written Task 2, read Task 3. ✅
- `_model.state.baro.altitudePrev` (`float`) — defined Task 1, written+read Task 2. ✅
- `VectorFloat::getRotated(const Quaternion&)` — confirmed at `lib/AHRS/src/helper_3dmath.h:295`. ✅
- `ACCEL_G` — confirmed at `lib/Espfc/src/ModelState.h:133`. ✅
- `_model.state.accel.adc` — confirmed `VectorFloat` at `ModelState.h:361`. ✅
- `_model.state.attitude.quaternion` — confirmed `Quaternion` at `ModelState.h:378`. ✅
