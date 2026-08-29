# One Altitude Controller — Design Spec

**Date:** 2026-08-29
**Status:** Approved
**Issues:** **A2** (two competing altitude controllers), **A3** (`MODE_ALTITUDE_HOLD` unused)
**Roadmap:** Phase 0, step 0.4

---

## Problem

Two controllers command the same physical axis, with no arbitration between them.

| | `Control::AltController` | `MavlinkManager::updateTakeoffControl()` |
|---|---|---|
| Law | cascaded P → PID | PI+D, single loop |
| Input signal | `state.altEst.z` / `.vz` (estimator) | `state.baro.altitude` (raw-ish) |
| Output | `setpoint.rate[AXIS_THRUST]`, `[-1,+1]` | `rc.channels[AXIS_THRUST]`, microseconds |
| Rate | control tick (1–4 kHz inner, 10 Hz outer) | 50 Hz |
| Integrator | own | own |
| Entry point | `Controller::altHoldLoop()` | `MavlinkManager::update()` |

The takeoff controller writes throttle into **synthetic RC channels**, which re-enter
at the top of the pipeline. So when `FC_ALT_EN` is set during a guided takeoff:

1. the takeoff controller writes e.g. 1700 µs into `rc.channels[AXIS_THRUST]`;
2. `Input` maps that to `input.ch[AXIS_THRUST] ≈ +0.4`;
3. `altHoldLoop()` reads that as a **climb-rate command** of ~0.75 m/s and walks
   its target upward every tick;
4. `AltController` then overwrites `setpoint.rate[AXIS_THRUST]`, discarding the
   throttle the takeoff controller just computed.

Each controller is individually plausible; together they are a positive-feedback
loop with a target that never stops climbing. This violates rule 1 in `CLAUDE.md`
("one controller per physical axis") as directly as it can be violated.

## Goal

One control law on the vertical axis. `MAV_CMD_NAV_TAKEOFF` becomes a *setpoint
source*, not a controller.

## Non-goals

- A navigation state machine. Sequencing (`TAKEOFF → HOLD → GOTO → LAND`) is Phase 4.
  This spec delivers the minimal "climb to target, then hold".
- Estimator staleness detection. `altEst.valid` latches true on convergence and
  never falls; making it fall is Phase 1 work (tracked as new issue **A9**).
- Landing. `MAV_CMD_NAV_LAND` stays unimplemented.

---

## Design

### 1. Takeoff becomes a setpoint source

`handleTakeoffCommand()` keeps its validation and arming behaviour, and then, instead
of seeding a PI+D controller, sets the target on the one controller:

```cpp
baro.altHoldTarget = altEst.z + targetRelativeAltitudeM;
baro.altHoldEnabled = true;
baro.altHoldInit = true;    // target is already latched; do not re-latch to current z
```

`updateTakeoff()` (renamed from `updateTakeoffControl()`) keeps only the parts that
are not a control law: liveness checks, synthetic RC for the axes the FC still has
no other source for, and completion detection.

### 2. Frames

The target must live in the **estimator frame**, because that is the frame
`AltController` compares against (`altTarget - est.z`).

`altEst.z` is height above the reference the estimator captured at startup;
`baro.altitude` is bias-corrected baro height on a different reference. The old
code mixed them — it set `takeoff.targetAltitude = baro.altitude + relative` and
`altHoldLoop()` latched `altHoldTarget = altEst.z`. Using `altEst.z + relative`
throughout removes the mismatch.

`MAV_CMD_NAV_TAKEOFF`'s param7 is altitude **relative to the takeoff point**, which
is what the estimator's ground reference already means, so the mapping is direct.

### 3. Synthetic RC, minus throttle

`updateTakeoff()` still injects roll/pitch/yaw centred and AUX1 high, because in
SITL there is no other RC source and the FC needs an arming switch and centred
attitude sticks. It now writes **`PWM_RANGE_MID` on throttle**:

```cpp
rc.channels[AXIS_THRUST] = PWM_RANGE_MID;   // centre: "hold", not a climb command
```

Centre stick maps to `input.ch[AXIS_THRUST] == 0`, which `altHoldLoop()` reads as
inside its ±0.10 deadband — no climb-rate command, no target walk. The altitude
controller owns thrust outright.

This is the crux of the fix: the takeoff path stops expressing thrust at all.

### 4. Completion

Takeoff is *reached* when `|altHoldTarget - altEst.z| < TAKEOFF_ALT_TOLERANCE_M`
for `TAKEOFF_SETTLE_US`. On reaching it, `takeoff.reached = true` and the target
stays where it is — which is exactly altitude hold, so nothing needs to change
mode. `takeoff.active` stays true so that pilot-override detection keeps working.

### 5. Degraded behaviour (rule 7)

| Condition | Behaviour |
|---|---|
| `altEst.valid` false at command time | reject with `MAV_RESULT_TEMPORARILY_REJECTED` |
| `altEst.valid` goes false while active | abort takeoff, disable alt hold → manual throttle |
| HIL sensors time out | abort takeoff, disable alt hold → manual throttle |
| disarm / arm switch released | abort takeoff, disable alt hold |
| pilot moves a stick past threshold | abort takeoff, **leave alt hold as the pilot set it** |

"Abort" means `stopTakeoff()`, which clears `takeoff.active` and, except in the
pilot-override case, clears `baro.altHoldEnabled`. With alt hold off,
`setpoint.rate[AXIS_THRUST]` falls back to the throttle stick — a mode a pilot
can fly, per rule 7.

The pilot-override case deliberately does *not* disable alt hold: a pilot who
nudges roll during a guided climb should not also lose height hold. This differs
from the old behaviour only in that there is no second controller to hand back to.

### 6. `MODE_ALTITUDE_HOLD` (A3)

`baro.altHoldEnabled` becomes one of two ways in:

```cpp
const bool enabled = _model.isModeActive(MODE_ALTITUDE_HOLD) || baro.altHoldEnabled;
```

The AUX-switch mode and the MAVLink flag are OR'd rather than one overriding the
other, so a guided takeoff works on an airframe with no alt-hold switch, and a
pilot's switch works with no GCS attached. Rising-edge latching is unchanged: the
target is captured on the first tick where `enabled` is true and `altHoldInit`
is false.

---

## State removed

`MavlinkTakeoffState` loses every field that existed only to serve the deleted
control law:

```
baseAltitude   lastError   integralError   lastControlUs   throttleUs
```

leaving `active`, `targetAltitude`, `targetRelative`, `startUs`, `reached`,
`reachedUs`. The gain constants `TAKEOFF_P_GAIN_US_PER_M`, `TAKEOFF_I_GAIN_US_PER_M_S`,
`TAKEOFF_I_MAX_US`, `TAKEOFF_D_GAIN_US_PER_MS`, `TAKEOFF_HOVER_THRUST_US` and
`TAKEOFF_CONTROL_INTERVAL_US` are deleted outright.

## Verification

- Host unit tests over the takeoff→alt-hold handoff would need a `MavlinkManager`
  harness that does not exist yet; the behaviour is instead pinned by a scenario.
- New SITL scenario `takeoff`: send `MAV_CMD_NAV_TAKEOFF` for 4 m, assert the
  aircraft climbs, settles within tolerance, and **holds without drift** — the
  drift assertion is what would have caught A2, since the two-controller
  interaction produced an unbounded climb.
- New SITL scenario `takeoff_althold`: takeoff *with* `FC_ALT_EN` already set.
  This is the exact combination that triggered A2 and must now be a no-op.
- Existing `hold` / `noise` scenarios must stay green: alt hold via the stick path
  is unchanged.

## Safety path

`MavlinkManager` arming and RC injection are reachable while armed. The changes
here narrow what the takeoff path can command (it no longer writes throttle) and
add abort conditions; they do not add a way to arm. Called out per rule 8.
