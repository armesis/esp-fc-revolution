# ESP-FC MAVLink Roadmap (SITL + HITL + Embedded)

## Purpose

Define one MAVLink integration that is shared by SITL, HITL, and embedded firmware so behavior stays consistent across transports.

## Confirmed Decisions (2026-02-26)

- Dialect policy: MAVLink 2 using `minimal` + `common` only (no custom dialect in v1).
- RC source for v1: `RC_CHANNELS` only.
- Platform rollout order: ESP32 first, then ESP8266 and RP2040.

## V1 Message Scope

- Inbound to ESP-FC:
  - `HIL_SENSOR` (imu/baro/mag fields)
  - `RC_CHANNELS`
- Outbound from ESP-FC:
  - `HIL_ACTUATOR_CONTROLS`
  - `HEARTBEAT`
- Optional control helper:
  - `COMMAND_LONG` with `MAV_CMD_SET_MESSAGE_INTERVAL` for stream rate negotiation

## Architecture Goal

- Keep MAVLink logic transport-agnostic.
- Use the same encode/decode and field mapping in all targets.
- Swap only transport endpoints:
  - SITL: UDP socket transport
  - HITL/embedded: UART transport via serial function routing

## Implementation Phases

### Phase 0 - Protocol Contract

- Freeze units, axes, timestamp policy, sequence/drop handling, and rate targets.
- Document exact accepted/produced messages and required fields.

### Phase 1 - MAVLink Core Module

- Add parser/serializer/routing module with no dynamic allocation in fast paths.
- Support configured `sysid`, `compid`, and stream intervals.

### Phase 2 - Runtime Wiring (Embedded Included)

- Integrate into serial runtime under `SERIAL_FUNCTION_TELEMETRY_MAVLINK`.
- Update serial function allow-mask/config sanitization so MAVLink is not stripped.
- Keep MSP/CRSF behavior unchanged.

### Phase 3 - SITL Transport Endpoint

- Add UDP endpoint reusing the same MAVLink core.
- Avoid SITL-only behavior differences in protocol mapping.

### Phase 4 - Sensor/Actuator Adapters

- Map inbound HIL sensor and RC data into ESP-FC state.
- Map motor/output state to `HIL_ACTUATOR_CONTROLS`.

### Phase 5 - Verification

- Unit tests for parser, CRC, message pack/unpack.
- Integration tests for SITL loop stability.
- HITL smoke tests on ESP32 hardware.

## Non-Goals For V1

- Mission protocol, parameter protocol, camera/gimbal, and custom dialect messages.
- Full GCS feature parity.

## Exit Criteria For V1

- Same MAVLink behavior on SITL and ESP32 embedded target.
- Stable closed loop with simulator sensor input and actuator output exchange.
- No regression in existing MSP/CRSF pipelines.

## Current Status (2026-02-26)

- Implemented:
  - Phase 1 (MAVLink core module)
  - Phase 2 (serial runtime wiring with `SERIAL_FUNCTION_TELEMETRY_MAVLINK`)
  - Phase 3 (SITL UDP transport endpoint)
  - Phase 4 (HIL sensor/RC in, actuator/heartbeat out)
- Verified with host SITL smoke test:
  - inbound `HIL_SENSOR` + `RC_CHANNELS`
  - outbound `HEARTBEAT` + `HIL_ACTUATOR_CONTROLS`
- Remaining for full closure:
  - parser/codec unit tests and broader regression tests (Phase 5)
  - hardware HITL smoke validation on ESP32
