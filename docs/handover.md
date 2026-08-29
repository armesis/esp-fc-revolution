# Handover — picking this up on a local machine

**Written:** 2026-08-10, at the end of the cleanup session that produced commits
`69fae8b`..`bf92878`.
**Updated:** 2026-08-29 — Phase 0 step 0.4 (A2, A3) and 0.6 (T3) closed; A5 and
A10 found and fixed along the way. See §5 and §8, which are the parts that moved.
**Audience:** the next agent (or human) continuing this work, on a local machine
rather than in the cloud container.

Read [`CLAUDE.md`](../CLAUDE.md) and [`context.md`](context.md) first — this file
assumes them and only covers what is specific to the handover.

---

## 1. What changed, in one paragraph

The fork's autonomy work was audited, documented and partly repaired. Ten issues
were fixed, four of them serious enough that **nothing measured in simulation
before this session was trustworthy**: the vertical velocity estimate was
permanently zero in SITL, the MAVLink decoders rejected every message from a
standards-compliant sender, the SITL clock was a call counter rather than a
clock, and altitude hold used the wrong throttle scale. Altitude hold now works
closed-loop on the vertical axis, with 36 host unit tests and 5 scripted SITL
scenarios to keep it working. The full register is
[`open-issues.md`](open-issues.md); the narrative is in the last two entries of
[`sitl-notebook.md`](sitl-notebook.md).

---

## 2. First thing to do on the local machine

**Verify the one change that could not be tested in the container.**

Gazebo was not installed in the cloud environment (`gz-transport13` missing, no
package manager access), so everything was validated against a purpose-built
headless rig instead. One change has therefore *never* been run against real
physics:

> `sim/model/model.sdf` — the `<pose>0 0 0 3.14159265 0 0</pose>` on the
> `imu_sensor` element was **removed**.

The reasoning (recorded in `open-issues.md` **A1**): Gazebo's IMU reports
specific force in the sensor frame, which for an unrotated Z-up sensor is
+9.81 m/s² on Z at rest — exactly the firmware's convention. The π rotation was
added to compensate for a firmware sign flip that was itself wrong, and it had
the side effect of inverting **gyro Y and Z**, because
`sim/bridge/espfc_gz_bridge.cpp:607-609` passes `angular_velocity` through
unmodified. That should have destabilised pitch and yaw in simulation.

So, before anything else:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release   # bridge builds now that Gazebo exists
cmake --build build -j
./sim/launch_all.sh --mode qgc
```

Check, in order:
1. At rest on the ground, the FC's accel Z reads about **+9.81**, not −9.81.
2. `ALT_EST` sits near 0 and `VZ_EST` near 0 while stationary.
3. Roll the model in Gazebo and confirm the FC's attitude follows in the *same*
   direction — this is what the removed `<pose>` would have broken.
4. Only then try arming and flying.

If the gyro signs are wrong, fix them **in the bridge**, not by re-adding the
SDF pose and not by editing firmware (rule 2 in `CLAUDE.md`).

---

## 3. Environment setup

```bash
# host tests + SITL, no Gazebo needed
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DESPFC_BUILD_GZ_BRIDGE=OFF
cmake --build build -j
ctest --test-dir build            # 36 tests, 3 suites

# closed-loop scenarios (needs pymavlink; no Gazebo, no GUI)
pip install pymavlink
python3 tools/sitl_scenario.py    # 5 scenarios, ~80 s wall clock

# with Gazebo present, drop the -DESPFC_BUILD_GZ_BRIDGE=OFF
```

Notes that will save time:
- CMake fetches ArduinoFake and Unity from GitHub on first configure. Offline:
  `-DESPFC_SITL_FETCH_ARDUINOFAKE=OFF -DESPFC_TESTS_FETCH_UNITY=OFF` with
  sources under `third_party/`.
- The scenarios run in **real time** and bind UDP `14561` (deliberately not
  `14560`, so they do not collide with a running Gazebo stack). They start and
  stop `build/espfc_sitl` themselves.
- `pio` was not available in the container, so `pio test -e native` and
  `pio run -e esp32` are **unverified since this work began**. Check the ESP32
  build compiles early — `ModelState.h`, `SensorManager` and `Control/` all
  changed.

---

## 4. Two test layers, and what each is worth

| Layer | Command | Covers | Does **not** cover |
|---|---|---|---|
| Host unit tests | `ctest --test-dir build` | MAVLink codec/parser, altitude estimator, altitude controller | anything involving the real loop, timing, or transport |
| SITL scenarios | `python3 tools/sitl_scenario.py` | the real binary, closed loop: estimation, altitude control, arming, MAVLink transport | **attitude and rate control**, mixing, torques |

`tools/sitl_scenario.py` models the **vertical axis only** — the aircraft is
always level, torques are ignored, and the four motor commands are averaged into
one collective thrust. This is stated at the top of the file and is worth
repeating because it is easy to over-read a green run: *it says altitude hold
works; it says nothing about whether the aircraft flies.*

Filling that gap is the main thing a local machine unlocks. A Gazebo-backed
scenario in the same style — scripted, asserted, headless where possible — is
the highest-value addition available right now.

---

## 5. Where to pick up

Phase 0 of [`roadmap-autonomy.md`](roadmap-autonomy.md), step **0.5**.

**Steps 0.4 and 0.6 are done** (2026-08-29). There is now one altitude controller:
the guided-takeoff control law is deleted, and `MAV_CMD_NAV_TAKEOFF` sets a target
on `AltController` (**A2**). `MODE_ALTITUDE_HOLD` is wired to an AUX switch and
gated on estimator validity (**A3**). CI builds SITL and runs both suites (**T3**).

Fixing those uncovered a stability bug that had been mislabelled: **A5**, filed
"low", was the D term dividing a measured velocity change by a *nominal* loop
period. It made every step command unstable — the first guided-takeoff scenario
climbed past 100 m against a 4 m command. `dt` is now measured. Read the
2026-08-29 entry in [`sitl-notebook.md`](sitl-notebook.md) before touching
`AltController`; it records a wrong diagnosis as well as the right one.

**Next task: one parameter table (P1/P2).**

Alt-hold gains live on `BaroState`, are writable only over MAVLink, and are lost
on every reboot. Three parameter systems (`ModelConfig`/CLI, MSP, MAVLink) each
know a different subset. A single descriptor table backing all three is the
Phase 0 exit criterion still outstanding.

Then, in order: **S1** (move the alt-hold gains off `BaroState` — largely
subsumed by P1), **A9** (make `altEst.valid` fall when baro samples stop; every
consumer already checks it, which is exactly why it must not lie), **S3**, and
the **R** hygiene items.

Add a scenario for each behavioural change. The rig has now found seven real
bugs; it remains the cheapest verification in the project.

## 6. Decisions still open

These were raised and not answered. They shape Phases 2–5, so they are worth
settling before the position work starts:

1. **Horizontal position source** — GPS only, optical flow + rangefinder, or a
   generic correction-source interface for both? GPS-only is far less work and
   reaches position hold fastest; flow is what indoor hobby autonomy actually
   needs. This decides the Phase 2 estimator and its sensor drivers.
2. **Upstream mergeability** — is staying mergeable with `rtlopez/esp-fc` a hard
   constraint? It limits how freely `Controller`, `ModelState` and `Actuator`
   can be restructured, and it is the main tension in the P1 parameter work.
3. **First-flight target** — ESP32 or ESP32-S3? Sets the CPU budget for the new
   layers. Deferrable, but the budget stays unknown until it is answered.

---

## 7. Things that will bite

Beyond the landmine list in `CLAUDE.md`:

- **`pio` builds are unverified since this session.** Nothing was compiled for
  ESP32 here. Check that first if you plan to touch hardware.
- **The scenario rig is real-time.** A 30 s scenario takes 30 s. Do not add
  scenarios longer than they need to be.
- **`micros()` on SITL is now a real monotonic clock** (`clock_gettime`). If you
  add ArduinoFake mocks anywhere, do not reintroduce a counter — see **M2**.
- **Do not re-add minimum-length checks to MAVLink decoders.** `Parser::finish()`
  owns zero-extension; a length guard silently drops compliant traffic — see **M1**.
- **The estimator gates on `state.altEst.valid`.** Anything new that consumes
  `z` or `vz` must check it, or it will act on an unconverged reference.
- **Nothing here has ever run on real hardware.** Do not let docs or commit
  messages drift into implying otherwise.

---

## 8. Verification status at handover

Re-run 2026-08-29, in the cloud container:

```
cmake --build build -j                    OK
ctest --test-dir build                    3/3 suites, 39/39 tests
python3 tools/sitl_scenario.py            7/7 scenarios
  boot            nothing arms unbidden, motors idle
  estimator       stationary drift < 0.001 m
  arm             arms only on request
  hold            7.74 m, drift +0.05 m, RMS 0.011 m
  noise           15 cm baro noise, RMS 0.013 m
  takeoff         NAV_TAKEOFF 4 m -> 4.00 m, drift -0.01 m, RMS 0.002 m
  takeoff_althold same with FC_ALT_EN preset (the A2 trigger), RMS 0.001 m
./build/espfc_sitl                        starts, binds UDP, creates MSP PTY
pio run -e esp32                          NOT RUN — no PlatformIO in the container
Gazebo stack                              NOT RUN — Gazebo not installed
```

Unchanged since 2026-08-10 and still the two gaps that matter: **nothing has been
compiled for ESP32 since this work began**, and **nothing has run against real
physics**. Both need a local machine. §2 says what to check first.
