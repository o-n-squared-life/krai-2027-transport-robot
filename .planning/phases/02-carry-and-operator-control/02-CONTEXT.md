# Phase 2: Carry and operator control - Context

**Gathered:** 2026-11-28  
**Status:** Ready for planning; execution depends on Phase 1 and physical acceptance requires qualified bench evidence.

<domain>
## Phase Boundary

Deliver standalone Teensy pickup, carry, release, Mustika handover, Retry and manual arbitration under OPS-01 and GRIP-01 through GRIP-04. Exercise zone and pose permissions with fixtures; do not authorize real release from fixture evidence. Live field pose and fences belong to Phase 5; ROS transport belongs to Phase 6.
</domain>

<decisions>
## Implementation Decisions

### Uncertain inventory

- **D-01:** Stationary visual inspection and a deliberate reconciliation may restore inventory trust only for verified empty or a visibly verified Earth/Sky count within 0–3. If type or count cannot be verified, keep it uncertain. Reconciliation is not authority to open the grip or move a load.
- **D-02:** The in-match count correction must not clear known or ambiguous Mustika occupancy. Preserve its interlock through Retry and Resume; ambiguous occupancy requires supervised verification before it can be cleared.
- **D-03:** Stage the corrected count first and require a separate deliberate confirmation to commit it. Cancel staging when the safe state is lost. Preview the staged count with a distinct cue, including explicit zero, and end preview on commit or cancel. Never treat a preview as committed inventory.

### Retry and interrupted actions

- **D-04:** Resume uses a new Start/Options hold and confirmed Start/Retry Zone evidence. Absent, stale or outside-zone evidence keeps the system in Retry Hold and prevents pose reset. Retain the Retry Hold indication and give a short zone-refusal cue distinct from inventory or lift inhibits shown after Resume.
- **D-05:** In the confirmed zone, Resume may reset the attempt and resume the control session even if inventory is unresolved. Keep all evidence-dependent movement, release and pickup inhibited. Preserve physically held inventory and grip; do not restart cancelled navigation, macros or gripper transactions on neutral input, reconnect or Resume.
- **D-06:** An interrupted pickup with an unverified result preserves the grip and uses the standard uncertain-inventory cue. Require stationary reconciliation rather than replaying or completing the old transaction on Resume. Cancel a pre-release Mustika chord; after any committed release, do not issue it twice or infer empty. If occupancy is ambiguous, use the standard uncertainty cue and keep the Mustika lockout through Resume until supervised verification. Any new handover still needs fresh legal stationary pose, fresh visual support confirmation and the continuous 300 ms operator chord.

### Planner discretion

Choose nonconflicting confirmation controls and cue patterns consistent with `docs/OPERATOR_UX.md`; exact mappings, polarity, hardware-safe outputs and timings must come from qualified evidence, not guesses. General fault-indication design and mechanism qualification details were not selected for further discussion.
</decisions>

<canonical_refs>
## Canonical References

Read these before planning or implementing:

- `AGENTS.md` and `.planning/PROJECT.md`: standalone ownership, safety guardrails, and hardware qualification.
- `.planning/ROADMAP.md` and `.planning/REQUIREMENTS.md`: Phase 2 boundary and acceptance criteria.
- `.planning/phases/01-standalone-manual-drive/01-CONTEXT.md`: qualified authority, fail-closed setup and deliberate re-arm.
- `docs/DECISIONS.md` (ADR-005 to ADR-007) and `docs/TASK_BACKLOG.md` (Phase 2 portions of T2.2 and T2.3): Teensy FSM, local arbitration and mandatory interlocks.
- `docs/OPERATOR_UX.md`: input gestures, baseline indicators and operator flow.
- `docs/SYSTEM_REFERENCE_AND_GUIDE.md` and `docs/HANDOVER_AND_FIELD_LOGIC.md`: gripper sequence, safe carry, handover constraints and zone definitions.
- `docs/STATE_MACHINE_AND_FMEA.md` and `docs/HARDWARE_MAPPING.md`: project-designated references; both currently show ICD content rather than the advertised FSM and pin-map detail. Do not infer a missing state transition, pin assignment or valve behavior from those copies; use requirement, ADR and operator contracts and flag any remaining discrepancy.
- `docs/TEST_AND_CALIBRATION.md` and `docs/DEV_SETUP.md`: software gates, wheels-up prerequisites and separation of bench from field acceptance.
</canonical_refs>

<code_context>
## Existing Code Insights

Prowl reported no workspace index, and targeted artifact discovery did not find the expected PlatformIO manifest or firmware sources. Phase 1 is planned; verify its actual outputs before relying on them. Reuse its Teensy gamepad/authority path, typed configuration, clock and native harness once available. Integrate gripper policy and command cancellation into that authority path; do not create a second control owner or bypass the independent E-Stop.
</code_context>

<specifics>
## Planning Notes

Lift feedback remains hardware-TBD. Use fresh qualified lift evidence for loaded travel, not elapsed time. Plan distinct native cases for staged zero versus committed empty, cancelled reconciliation, zone refusal versus successful restricted Resume, and lost evidence before versus after release commitment. Keep bench clearance, valve response and retention evidence separate from simulation; missing evidence blocks loaded-operation acceptance. Do not auto-flash.
</specifics>

<deferred>
## Deferred Ideas

No new scope requested. Live pose/field permissions remain in Phase 5 and ROS 2 transport in Phase 6. Hardware selection and electrical/mechanical design are not decided by this discussion.
</deferred>
