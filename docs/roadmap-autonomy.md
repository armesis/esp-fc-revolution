# Roadmap to Autonomous Flight

The staged plan from "an FC with a shaky altitude hold" to "a quad that takes off,
holds position, flies to a waypoint and lands". Each phase has an **exit
criterion** that is a measurement, not a feeling.

Status: **Phase 0 nearly complete** (started 2026-08-10; 0.4 and 0.6 closed
2026-08-29). Only the parameter work (0.5) and the `BaroState` cleanup remain.
Everything below Phase 0 is a proposal open for discussion — see §Decisions.

---

## Phase 0 — Cleanup & foundations

**Why first:** Phases 1–4 all add layers on top of the altitude/estimation code.
Building on the current arrangement (two controllers, gains in `BaroState`,
params that do not persist, no tests) means paying the cost of every one of those
problems four more times.

| Step | Issue | Work |
|---|---|---|
| 0.1 | **A1**, **A7** | ✅ done — standard specific force in firmware, SDF pose removed, convention pinned by tests. Uncovered A7: the estimate was dead in SITL entirely. |
| 0.2 | **T1** | ✅ done — `tests/` under ctest, 32 tests, controllable clock. |
| 0.3 | **S1**, **S2** | 🟡 partial — `AltitudeEstimator` extracted (S2 done, A6 done). The alt-hold *gains* are still on `BaroState` (S1 open). |
| 0.4 | **A2**, **A3** | ✅ done — one altitude controller. Takeoff's control law deleted; `MAV_CMD_NAV_TAKEOFF` now sets a target on `AltController`. `MODE_ALTITUDE_HOLD` wired to an AUX switch and gated on estimator validity. Uncovered **A5**/**A10**: the D term was unstable on any step command. |
| — | **M1**, **M2**, **A8** | ✅ unplanned, found by the scenario runner: MAVLink v2 truncation rejected, SITL clock was a call counter, alt hold used the wrong throttle scale. All three had to be fixed before any closed-loop result meant anything. |
| 0.5 | **P1**, **P2** | ⬜ next — single parameter descriptor table backing `ModelConfig` + MAVLink + CLI. Gains persist. |
| 0.6 | **T2**, **T3** | ✅ done — `tools/sitl_scenario.py` runs the SITL binary closed-loop headlessly, 7 scenarios green (T2). `.github/workflows/sitl.yml` builds SITL and runs both suites on every push (T3). The Gazebo bridge is still not built in CI. |
| 0.7 | **R1–R3** | 🟡 partial — `tools/` exists; the root Python scripts have not moved yet. |

**Exit criterion:** `cmake --build build && ctest` green in CI; one altitude
controller in the tree; alt-hold gains survive a reboot; a scripted SITL run
produces a pass/fail line.

---

## Phase 1 — Trustworthy altitude

Make the Z axis genuinely solid before touching X/Y, because every horizontal
manoeuvre perturbs altitude and a marginal altitude loop will be blamed for
position-loop bugs.

- Altitude estimator on the control tick, not the baro tick (**S2**, **A6**).
- ~~Measured `dt` in the controller (**A5**)~~ — done early, in Phase 0: it turned
  out to be a stability bug, not a refinement.
- Estimator staleness: make `altEst.valid` fall when baro samples stop (**A9**).
- Climb-rate limit, jerk limit, and a proper throttle-to-hover-thrust feedforward
  so the integrator is not doing the trim work alone (**A4**).
- Land detector (low thrust + low velocity + low vibration for N ms).

**Exit criterion:** in Gazebo, hold 5 m for 5 minutes with < 0.25 m RMS error and
no drift; commanded step 5 m → 10 m settles within 4 s with < 15 % overshoot;
survives a 50 % thrust-model change without retuning.

---

## Phase 2 — Horizontal state estimation

The genuinely new engineering. Nothing in the tree estimates horizontal position
or velocity today; GPS is parsed and discarded.

- Define the local NED frame and its origin (set at arming).
- Per-axis complementary filter: accelerometer integration corrected by GPS
  position/velocity, same shape as the altitude estimator, one instance per axis.
- Health/validity signalling — every consumer must be able to ask "is this
  estimate trustworthy right now" and act on "no".
- Simulate GPS in the bridge (`HIL_GPS`) with configurable noise, latency and
  dropout, so degradation can actually be tested.

**Deliberately not an EKF.** Three loosely-coupled complementary filters with
explicit health flags, per `context.md` §1.

**Exit criterion:** in Gazebo with simulated GPS noise, estimated position tracks
ground truth within 1 m RMS during a 10 m/s translation; a 3-second GPS dropout
degrades gracefully and flags itself.

---

## Phase 3 — Position & velocity control

- Velocity controller (XY): PID on velocity error → acceleration setpoint.
- Acceleration → attitude setpoint conversion (tilt + collective thrust), with
  tilt limiting.
- Position controller (XY): P on position error → velocity setpoint, with
  velocity limiting.
- Setpoint arbitration: one place decides which layer owns which axis, so
  "position hold on XY, pilot on Z" is expressible.

**Exit criterion:** position hold within 0.5 m in still air and within 1.5 m in a
5 m/s simulated wind; a 20 m step completes without overshoot beyond 2 m.

---

## Phase 4 — Navigation

- One navigation state machine: `IDLE → ARMED → TAKEOFF → HOLD → GOTO → LAND`,
  owning setpoints and transitions, replacing the ad-hoc takeoff logic in
  `MavlinkManager`.
- MAVLink `MAV_CMD_NAV_TAKEOFF` / `NAV_LAND` / `DO_REPOSITION` mapped onto it.
- Failsafe policy per state: what happens on RC loss, GPS loss, low battery,
  estimator divergence — and it must always resolve to something survivable.

**Exit criterion:** a QGC-commanded takeoff → goto → land completes unattended in
Gazebo, ten times in a row, scripted.

---

## Phase 5 — Hardware

- HITL on real ESP32 hardware (needs **S3**: sensor injection without arming
  bypass).
- CPU/memory budget check — the ESP32 is already running a 1–4 kHz loop; measure
  before assuming the new layers fit.
- Bench tests: props off, then tethered.
- First real flight, in the order altitude hold → position hold → guided.

**Exit criterion:** an outdoor position hold, on hardware, with logs.

---

## Decisions to make

Open questions where the answer changes the work. Worth settling before Phase 0
finishes.

1. **Horizontal position source.** GPS only? Or optical flow + rangefinder for
   indoor flight? These imply different estimators, different sensor drivers, and
   different achievable accuracy. GPS-only is far less work; flow is what most
   hobby indoor autonomy actually needs.
2. **Do we keep Betaflight/MSP compatibility as a hard constraint?** It costs us
   in the parameter work (P1) — a clean parameter system and MSP's fixed layout
   pull in different directions.
3. **How much do we care about staying mergeable with upstream esp-fc?** A yes
   constrains how much of `Controller`, `ModelState` and `Actuator` we are willing
   to restructure.
4. **Target hardware for the first real flight.** ESP32 or ESP32-S3? The S3 has
   more headroom, and the answer sets the CPU budget for Phases 2–4.
5. **Is `Fusion`'s attitude estimate good enough** to build a position loop on, or
   does Phase 2 also need attitude estimator work? Unknown until measured against
   Gazebo ground truth — cheap to check, worth checking early.
