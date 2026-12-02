# Gripper And Mission Interlocks

**Status:** specification. No valve driver or FSM is implemented.
**Requirements:** GRP-01 … GRP-07.

## 1. Software Model

The rest of the system requests a logical action, never a raw valve pin:

```text
PickEarth, PickSky, PickMustika,
RaiseCarry, ReleaseBlock, HandoverMustika,
Retry, EmergencyHold
```

The gripper adapter translates a validated action into timed valve outputs.

## 2. Non-Blocking FSM

States:

```text
BOOT -> SELF_CHECK -> IDLE
IDLE -> PICKING -> HOLDING -> CARRYING -> RELEASING -> IDLE
IDLE -> HANDOVER_ARMED -> HANDOVER_RELEASE -> IDLE
ANY  -> FAULT_HOLD -> REARM_REQUIRED -> IDLE
```

Rules:

- no `delay()`,
- one action at a time,
- every transition has a timestamp and event marker,
- every state has a timeout,
- an interrupted action reports what physically happened, not just that it was
  cancelled.

## 3. Load Accounting

| Load | Count | Mustika allowed | Max blocks |
|------|-------|-----------------|------------|
| Earth/Sky blocks | 0…3 | Yes while zero | 3 |
| Mustika | 0…1 | Exclusive | 0 blocks |

The count is derived from confirmed events, not from button presses alone. A
release that is not confirmed keeps the count unchanged and raises a fault.

## 4. Interlocks

| Rule | Software enforcement |
|------|----------------------|
| Max three blocks | Reject pick/stack beyond 3 |
| No blocks with Mustika | Reject mixed state |
| Carry pose safe | Lock lift sequence before locomotion above the low-speed limit |
| No floor touch | Block release outside allowed zone; hold on uncertainty |
| Direct handover | Release only after visual support + operator chord |
| Retry | Cancel macro, preserve held blocks, reset Mustika state |

These interlocks are safety policy, not tuning. They may be more conservative
than the rulebook, never less.

## 5. Handover Sequence

1. Operator aligns TR in the Transfer Area.
2. BR visibly supports Mustika.
3. Operator holds `R1` + Right Action for at least 300 ms.
4. Firmware verifies load state, zone, and no active fault.
5. Valve pulse begins; release is logged with timestamp.
6. FSM verifies release event and transitions to retreat.

Any break in the chord before the threshold cancels the request. No macro,
timeout, sensor, or ROS service can substitute for the chord.

## 6. Retry

Retry:

- cancels navigation and macro,
- zeroes chassis command,
- holds the gripper in its current safe state,
- preserves block count,
- resets Mustika status,
- requires an operator pose/resume confirmation,
- does not physically release a held object.

Resetting a flag is not permission to drop a block.

## 7. Faults

| Fault | Response |
|-------|----------|
| Valve output mismatch | Hold safe, flag, require re-arm |
| Pressure low | Block heavy action, report |
| Action timeout | Hold last safe state, report |
| Position outside allowed zone | Inhibit release |
| E-Stop | Remove command, latch re-arm |
| Manual override | Cancel non-critical macro, preserve safe hold |

## 8. Bench Test

Minimum 20 cycles per action, with:

- measured actuation time,
- pressure at start/end,
- observed block retention,
- power-loss behavior,
- valve temperature/current if available.

Until `OD-04` and `OD-05` are closed, gripper behavior is bench-only.
