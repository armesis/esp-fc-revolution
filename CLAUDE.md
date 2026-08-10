# CLAUDE.md — working guide for this repository

## Read these first

1. [`docs/context.md`](docs/context.md) — what this project is, its state, its principles. **Always start here.**
2. [`docs/architecture.md`](docs/architecture.md) — the running system, mapped to files.
3. [`docs/glossary.md`](docs/glossary.md) — three vocabularies (Betaflight / PX4 / MAVLink) reconciled.
4. [`docs/open-issues.md`](docs/open-issues.md) — the debt register. Issue IDs (`A1`, `S1`, `P1`…) are referenced in commits.
5. [`docs/roadmap-autonomy.md`](docs/roadmap-autonomy.md) — phases and exit criteria.
6. [`docs/handover.md`](docs/handover.md) — session handover: what to verify first, where to resume.

Do not re-derive the architecture by grepping. If a doc is wrong, fix the doc as
part of your change.

## One-line summary

A fork of [rtlopez/esp-fc](https://github.com/rtlopez/esp-fc) — an ESP32 flight
controller — being extended with cascaded position/velocity control so it can fly
autonomously. Roughly: PX4's *capability*, at a fraction of its complexity.

---

## Build & test

```bash
# SITL (native Linux) — the primary development loop
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release      # add -DESPFC_BUILD_GZ_BRIDGE=OFF if Gazebo is absent
cmake --build build -j
./build/espfc_sitl

# Embedded firmware
pio run -e esp32

# Host unit tests for fork work (36 tests) — the primary suite
ctest --test-dir build

# Closed-loop SITL scenarios (needs pymavlink, not Gazebo)
python3 tools/sitl_scenario.py

# Upstream's unit tests
pio test -e native

# Full simulation stack (needs Gazebo)
./sim/launch_all.sh --mode qgc
```

Notes:
- CMake fetches ArduinoFake from GitHub on first configure. `-DESPFC_SITL_FETCH_ARDUINOFAKE=OFF` + sources in `third_party/ArduinoFake` for offline builds.
- The Gazebo bridge needs `gz-transport13` / `gz-msgs10`. **A container without Gazebo cannot configure CMake unless you pass `-DESPFC_BUILD_GZ_BRIDGE=OFF`.**
- SITL ports: FC binds UDP `14560`; bridge listens `14540`; QGC binds `14660`. MSP appears at `/tmp/espfc_msp`.
- `docs/development.md` has the full SITL / QGC / bridge operating manual.

---

## Rules for changes

These are not style preferences. Each one exists because it was violated and cost
real debugging time — see `docs/open-issues.md`.

1. **One controller per physical axis.** Two code paths writing the same setpoint is a bug (issue **A2**).
2. **No simulator-shaped constants in shared firmware.** If SITL disagrees with hardware about a sign or a scale, fix the simulator, the bridge, or gate it behind a target macro. Never edit a formula that real hardware also runs (issue **A1**).
3. **Sensor structs hold measurements; control structs hold gains and integrators.** Do not add anything to `BaroState` (issue **S1**).
4. **Estimators are separate objects with their own tests.** Not side effects of sensor drivers (issue **S2**).
5. **New control law ⇒ new host-side unit test.** There is a native toolchain; use it (issue **T1**).
6. **New tunable ⇒ it goes through `ModelConfig` and persists.** Do not add fields that only the MAVLink param table knows about (issue **P1**).
7. **Every outer-layer mode defines its degraded behaviour** when its estimate goes stale, and that fallback is a mode a pilot can fly.
8. **Safety-path changes get called out explicitly** in the commit body. `Actuator.cpp` arming flags, `Input.cpp` failsafe, and anything reachable while armed count as safety path.
9. **Units are radians, metres, m/s, microseconds** inside the firmware. Convert only at the protocol edge. State frames get a suffix (`...Ned`, `...Body`).
10. **Keep the upstream diff surgical**, and record it in `docs/differences-from-esp-fc.md`.

---

## Conventions

- **Branch:** `claude/esp-fc-autonomous-cleanup-iz0o0j`. Do not push elsewhere.
- **Commits:** conventional style — `feat(alt-hold):`, `fix(baro):`, `refactor(estimator):`, `docs:`, `test:`. Reference the issue ID when one applies: `fix(baro): correct az_world sign convention (A1)`.
- **Small commits.** The existing history is one-change-per-commit; keep it that way, it is what makes bisecting a control bug tractable.
- **Naming in new code:** say *rate loop* and *attitude loop*, not "inner"/"outer" (upstream's "outer loop" means attitude, which trips everyone up — see the glossary).

---

## Documentation duties

| File | Kind | What to do |
|---|---|---|
| `docs/context.md` | living | Rewrite when the project's state or direction changes |
| `docs/architecture.md` | living | Update when the system's shape changes |
| `docs/open-issues.md` | living | Add findings; mark items resolved with a date |
| `docs/glossary.md` | living | Add terms as they appear |
| `docs/roadmap-autonomy.md` | living | Update phase status and decisions |
| `docs/sitl-notebook.md` | **append-only log** | Add a dated entry for each meaningful experiment — what was tried, what happened, including failures. This is the raw material for the eventual write-up. |
| `docs/design/specs/` | per-feature | Design spec before a substantial feature, `YYYY-MM-DD-name-design.md` |
| `docs/design/plans/` | per-feature | Implementation plan, `YYYY-MM-DD-name.md` |
| `docs/differences-from-esp-fc.md` | living | Keep the upstream delta accurate |

---

## Landmines

Things that have already bitten, in this repo specifically:

- **Baro runs at ~20–50 Hz, the control loop at 1–4 kHz.** Any controller reading a baro-derived signal every tick reads a staircase. This caused the original alt-hold failure.
- **Accelerometer sign conventions.** `accel.adc` is specific force in m/s², body frame, reading **+ACCEL_G on Z when level and stationary**. Remove gravity with `(accel rotated to world).z - ACCEL_G`. Pinned by `tests/test_altitude_estimator.cpp` (issue **A1**, resolved). Do not "fix" this without reading that test.
- **`hilMode` means three different things** (simulated sensors / MAVLink RC source / arming bypass). Check which one you actually want (issue **S3**).
- **`setpoint.rate[AXIS_THRUST]` is not a rate, and it is not `0..1`.** It is throttle in **`[-1, +1]`** — centre stick `0`, idle `-1`, full `+1` (`Mixer::limitThrust` says so). `input.ch[AXIS_THRUST]` and `output.ch[AXIS_THRUST]` use the same scale. Assuming `0..1` is what made alt hold climb forever (issue **A8**).
- **`MODE_ALTITUDE_HOLD` is declared but unused** — alt hold is gated by `baro.altHoldEnabled`, set only over MAVLink (issue **A3**).
- **MSP alt-hold PID tuning is a no-op.** `config.pid[FC_PID_ALT]` is orphaned dead code (issue **S4**).
- **SITL's clock used to be a call counter.** `micros()` advanced per *call*, not per elapsed microsecond, so every rate and `dt` in simulation was meaningless (issue **M2**, fixed). If SITL timing ever looks impossible again, check `src/sitl_fake_bootstrap.cpp` first.
- **MAVLink 2 truncates trailing zero bytes.** A decoder that requires a full-length payload silently drops messages from every compliant sender (issue **M1**, fixed). `Parser::finish()` zero-extends; decoders must not re-add length checks.
- **Nothing in the fork's autonomy work has ever run on real hardware.** Do not write docs or commit messages that imply otherwise.
