# Phase 1: Standalone manual drive

**Gathered:** 2026-11-27  
**Status:** Ready for planning. Physical acceptance awaits hardware evidence.

<domain>
## Phase Boundary

Deliver robot-centric gamepad drive from the Teensy 4.1 to three STM32F103C8 modules with closed-loop steering and signed wheel velocity, local watchdogs, and hardwired E-Stop status handling. The laptop can be absent from cold boot through operation. Phase requirements are PLAT-01, PLAT-02, LINK-01 through LINK-03, MOD-01 through MOD-03, SAFE-01 and DRV-01.

</domain>

<decisions>
## Implementation Decisions

### Bench hardware

- **D-01:** Plan against the specified target boards. The gamepad model and USB Host connection, available board and complete-module counts, installed steering and drive sensors, actual pin/timer assignments, measured geometry and encoder scales, motor-driver safe-output behavior, and E-Stop wiring status are TBD. The user asked to continue before supplying the bench inventory.
- **D-02:** Use fixtures for native tests and all three simulated serial links. Keep physical outputs inhibited for any required configuration still marked TBD. Plan for a single secured module to verify its local feedback and outputs when one is available. Full Phase 1 physical acceptance requires all three installed modules, the verified gamepad, and real hardwired E-Stop evidence. A single-module result counts as commissioning evidence only.
- **D-03:** Run affected PlatformIO builds and native tests in the repository before any operator-run bench procedure. Record build commands, exit status, flash and RAM use. Physical checks require wheels clear of the floor and the hardwired E-Stop within reach. Any flashing requires explicit authorization and confirmed board/module identity.

### Existing safety decisions

- **D-04:** Keep actuator power isolation independent of firmware. Re-arm after E-Stop requires E-Stop released, neutral sticks, cleared faults and deliberate operator input. A stale, rebooted or unhomed module inhibits chassis motion until qualified feedback and explicit enable sequencing are restored.
- **D-05:** Hybrid steering seeds from a calibrated AS5600 and uses quadrature for the fast loop. Validate AS5600-only operation within reduced limits before enabling that profile. Loss of all valid steering feedback inhibits motion. Missing drive encoder feedback inhibits active drive.

### Planning defaults for choices left open

- Use deliberate arming after boot or loss of motion authority as the working default. Validate the exact operator gesture against the gamepad once selected. Reconnection alone cannot restore motion.
- Treat AS5600-only as a provisioned, validated startup profile. Plan for a stop and deliberate recovery on loss of the active steering source. Automatic in-motion switching remains an open behavior choice.
- Carry forward the proposed COBS, CRC-16, shared SI schema and 120 ms watchdog. Leave exact serialization, frame budgets, timeout tolerances and peripheral choices to research and planning within the approved bounds.

</decisions>

<canonical_refs>
## Canonical References

### Scope and acceptance

- `.planning/PROJECT.md` — Greenfield architecture, target hardware, and configuration constraints.
- `.planning/ROADMAP.md` — Phase 1 boundary and criteria.
- `.planning/REQUIREMENTS.md` — Phase requirements and traceability.
- `docs/TASK_BACKLOG.md` — Preserve applicable criteria and map each implementation plan to its source tickets in backlog order.
- `docs/TEST_AND_CALIBRATION.md` — Native kinematics tolerance, sensor calibration and physical gates.

### Hardware, operator input and fault behavior

- `AGENTS.md` — Project guardrails, validation and operator authorization requirements.
- `docs/DEV_SETUP.md` — Development and build environment.
- `docs/HARDWARE_MAPPING.md` — Target UART routing and interface references. Confirm installed wiring against hardware.
- `docs/SYSTEM_REFERENCE_AND_GUIDE.md` — Three-wheel geometry, REP-103 and steering sensor behavior.
- `docs/DECISIONS.md` — ADR-001 through ADR-003 and ADR-006 provide applicable domain constraints.
- `docs/ICD_AND_PROTOCOLS.md` — UART physical-layer references and fault cases. The greenfield link requirements define the new wire contract.
- `docs/OPERATOR_UX.md` — Stick layout and deliberate E-Stop re-arm behavior.
- `docs/STATE_MACHINE_AND_FMEA.md` — Fault scenarios for planning and test coverage.

</canonical_refs>

<code_context>
## Existing Code Insights

The workspace has a directory scaffold and reference documents. No PlatformIO manifest, firmware source, reusable drivers, or native test implementations were found. Phase 1 integration points are the gamepad and E-Stop inputs, three independent UARTs, per-module encoder and motor interfaces, and shared C++ control and codec libraries.

</code_context>

<specifics>
## Backlog Mapping

| Source tickets in backlog order | Applicable Phase 1 criteria |
|---|---|
| T0.1, T0.2 | REP-103 and native kinematic round-trip error below 1e-4. The extended 180° reversal behavior is scoped to Phase 4. |
| T0.3, T0.4 | Confirm module-to-UART order and measured geometry. Build both endpoints against a single binary schema. |
| T1.1, T1.2 | Validate absolute acquisition, bounded I2C timeout/recovery, hybrid and AS5600-only steering, and signed drive encoder scaling. |
| T1.3, T1.4 | Closed-loop velocity and 100–150 ms watchdog behavior, timestamped feedback, cumulative ticks, status flags and master-side staleness. Ramp brake verification belongs to field acceptance. |
| T2.3 | Boot, homing, fault inhibit, hardwired E-Stop status and deliberate re-arm. Retry belongs to Phase 2. |

</specifics>

<deferred>
## Later Phases

Gripper and Retry are Phase 2. Field-centric assists and odometry are Phase 4. Ramp tracking and field fences are Phase 5. ROS 2 integration is Phase 6. Web Serial tuning, logging and final match acceptance are Phase 7.

</deferred>
