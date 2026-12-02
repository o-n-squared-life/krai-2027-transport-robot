# Navigation And Mission

**Status:** specification. No path planner or Nav2 adapter exists yet.
**Requirements:** NAV-01 … NAV-07, GRP-05, GRP-06.

## 1. Field Model

The field model is a pure domain object. It owns:

- Red/Blue mirror transform,
- ramp regions and direction,
- Transfer Area geometry,
- virtual fence boundaries,
- start/retry zones,
- named poses and block slots.

Coordinate convention is REP-103 and millimetres at the field layer.

### Mirror

For the Blue side:

```text
x' = 11000 - x
y' = y
yaw' = -yaw
```

The transform is applied once at the field boundary. Internal algorithms must not
contain side-specific sign branches.

## 2. Known Field Constraints

| Item | Value | Source |
|------|-------|--------|
| Field length reference | 11000 mm | Competition docs |
| Red Transfer Area x | 1500 … 2500 mm | `HANDOVER_AND_FIELD_LOGIC.md` |
| Red Transfer Area y | 3700 … 4700 mm | Same |
| Red fence | `x <= 2500 mm` outer footprint | Rule 4.3.1/4.3.3 |
| Blue fence | mirrored | Rule 4.3 |
| Ramp incline | ≈9.7° | Hardware/field docs |

All values remain subject to the official rulebook revision and field
measurement. The code must load them from configuration, not hard-code them in
multiple places.

## 3. Path Model

```text
waypoints + constraints
        |
        v
  geometric smoothing
        |
        v
  velocity profile
        |
        v
  time/stamped trajectory
        |
        v
  tracker (Pure Pursuit or Go-To-Pose)
```

### Constraints

- maximum linear and angular velocity,
- maximum acceleration and jerk,
- minimum turning radius where relevant,
- ramp speed limit and heading lock,
- footprint/fence margin,
- start/end heading tolerance,
- no-reverse zones if configured.

### Ramp Rule

The 3500 × 1000 mm ramp has no side fence. The planner must keep the vehicle on a
straight, heading-locked segment and avoid lateral corrections that could leave
the ramp.

## 4. Pure Pursuit

Holonomic Pure Pursuit:

1. Select a lookahead point from the smoothed path.
2. Compute a velocity vector toward it.
3. Add heading correction only when the mission requires it.
4. Scale speed by path curvature and fence/ramp constraints.
5. Stop when the target is lost, pose is invalid, or the operator overrides.

The controller outputs a holonomic `Twist`, not a differential-drive command.

## 5. Terminal Go-To-Pose

Near the goal, switch to a position/heading controller with:

- position tolerance,
- heading tolerance,
- timeout,
- maximum terminal speed,
- success/failure status,
- preemption by manual override or Retry.

The transition is hysteretic to avoid oscillating between trackers.

## 6. Mission And Handover

Mission actions are event-driven and non-blocking:

```text
IDLE -> APPROACH -> ALIGN -> WAIT_OPERATOR -> ACTUATE -> VERIFY -> RETREAT
```

Every action has:

- a precondition,
- an event marker,
- a timeout,
- a safe abort,
- a status visible to the operator.

Direct Mustika handover requires visual support by BR and a hold of `R1` + Right
Action for 300 ms. There is no automatic release path.

## 7. Optional Sensors And Nav2

Distance sensors are adapters behind a `RangeSensor` port. Missing sensors:

- do not block startup,
- do not block manual drive,
- do not invalidate basic odometry,
- may reduce autonomous speed or disable a specific behavior.

Nav2/MPPI is a replaceable tracker/planner backend behind the same command
interface. Enabling it must not change:

- REP-103 frames,
- `/cmd_vel` semantics,
- manual priority,
- fence enforcement,
- E-Stop behavior.

## 8. Preemption And Failure

| Event | Response |
|-------|----------|
| Manual joystick motion | Cancel path/macro, switch to manual |
| Retry | Cancel path, hold blocks, reset Mustika state |
| Pose invalid | Stop auto, report, allow manual |
| Fence predicted | Clip inward motion, report |
| Tracker timeout | Stop and request operator action |
| Nav2 unavailable | Keep manual path; do not block startup |

## 9. Test Plan

Native/simulation:

- mirror round-trip,
- fence clipping on translated/rotated footprints,
- smoothing respects curvature and ramp limits,
- Pure Pursuit converges on straight/curved paths,
- terminal controller reaches tolerance without oscillation,
- preemption is immediate.

Field:

- straight ramp traversal,
- Transfer Area approach and retreat,
- Red/Blue mirrored route,
- handover rehearsal with operator hold,
- Retry during an active path.
