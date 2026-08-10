# Documentation index

## Start here

| Document | What it is |
|---|---|
| [`context.md`](context.md) | **Read first.** Why this fork exists, what state it is in, the design bet, the guiding principles. |
| [`architecture.md`](architecture.md) | The running system mapped to files: main loop, control data flow, estimation, the SITL path. |
| [`glossary.md`](glossary.md) | Betaflight / PX4 / MAVLink vocabularies reconciled. Read before arguing about "outer loop". |
| [`open-issues.md`](open-issues.md) | Technical debt register with stable issue IDs (`A1`, `S1`, `P1`…). |
| [`roadmap-autonomy.md`](roadmap-autonomy.md) | Phases 0–5 toward autonomous flight, with exit criteria and open decisions. |
| [`handover.md`](handover.md) | **Start here if you are picking this up fresh on a local machine.** What changed, what to verify first, where to resume, what is still unverified. |

Repository-wide working rules for agents and contributors live in
[`../CLAUDE.md`](../CLAUDE.md).

## Operating manuals

| Document | What it is |
|---|---|
| [`development.md`](development.md) | Build, flash, SITL with CMake, Gazebo bridge, QGC setup, launcher, Docker. |
| [`setup.md`](setup.md) | End-user setup guide (upstream). |
| [`wiring.md`](wiring.md) · [`connections.md`](connections.md) | Hardware wiring (upstream). |
| [`cli.md`](cli.md) | CLI command reference (upstream). |
| [`wireless.md`](wireless.md) | WiFi and ESP-NOW receiver (upstream). |

## Logs and history

| Document | What it is |
|---|---|
| [`sitl-notebook.md`](sitl-notebook.md) | **Append-only engineering log.** Dated entries for each experiment, including the ones that failed. Raw material for a future write-up. |
| [`differences-from-esp-fc.md`](differences-from-esp-fc.md) | Complete delta against upstream rtlopez/esp-fc. |
| [`mavlink-roadmap.md`](mavlink-roadmap.md) | MAVLink scope and phase status (Phase 5 verification still open). |

## Per-feature design work

| Directory | Contents |
|---|---|
| [`design/specs/`](design/specs/) | Design specs, `YYYY-MM-DD-name-design.md`. Written before implementation. |
| [`design/plans/`](design/plans/) | Implementation plans, `YYYY-MM-DD-name.md`. Task-by-task, checkbox-tracked. |

Existing:
- 2026-04-16 SITL diagnostic tool — [spec](design/specs/2026-04-16-sitl-diagnostic-tool-design.md) · [plan](design/plans/2026-04-16-sitl-diagnostic-tool.md)
- 2026-04-18 Cascaded altitude hold — [spec](design/specs/2026-04-18-cascaded-alt-hold-design.md) · [plan](design/plans/2026-04-18-cascaded-alt-hold.md)
- 2026-04-18 Vertical velocity estimator — [plan](design/plans/2026-04-18-vertical-velocity-estimator.md)

## Reference data

`calculations.ods`, `dshot_gcr_dump.txt`, `pyDrone_dump.txt`, `*.fzz` (Fritzing
schematics), `images/`.
