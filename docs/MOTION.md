# Motion, Kinematics And Odometry

**Status:** specification with a native inverse/forward skeleton.
**Requirements:** MOT-03, MOT-09, MOT-10, ODO-01 … ODO-05, NAV-01, NAV-02.

## 1. Coordinate Contract

REP-103 everywhere:

- `+x` forward,
- `+y` left,
- `+z` up,
- `+ωz` counter-clockwise viewed from above.

Module steering zero faces `+x`. Positive steering is CCW. Per-module sign
corrections live in configuration, never as hidden negations inside formulas.

## 2. Swerve Module Model

For module `i` at body position `(x_i, y_i)`:

```text
v_ix = vx - ωz * y_i
v_iy = vy + ωz * x_i
speed_i = hypot(v_ix, v_iy)
angle_i = atan2(v_iy, v_ix) - zero_i
```

The steering command selects the shortest valid rotation. If reversing drive
reduces travel by more than 90°, the implementation may flip the wheel and invert
speed, but the chosen representation must be explicit and hysteretic.

### Native Tests

The current test proves:

- pure `+x` produces zero steering and equal speeds,
- pure `+ωz` produces tangential speed equal to module radius,
- forward inversion recovers `vx`, `vy`, and `wz` for the symmetric fixture.

Forward kinematics solves the over-determined three-wheel system by least
squares, not by averaging module speeds. With an asymmetric fixture, inverse then
forward must recover the original twist within `1e-9`. If fewer than three
modules are healthy or the geometry is singular, the result is a zero twist and a
separate health fault.

Measured geometry replaces the fixture before any floor test.

## 3. Control Structure

```text
operator/ROS command
        |
        v
  arbiter (manual priority)
        |
        v
  body shaping: deadzone, slew, cosine scale, heading policy
        |
        v
  inverse kinematics
        |
        v
  module manager ── UART ──> slave control
```

### Steering

- Position PID with feedforward.
- Anti-windup and output saturation.
- Wrap-aware error in `[-π, π]`.
- Shortest-path target selection with hysteresis near 180°.
- Angle hold on stale command or watchdog.

### Drive

- Feedforward `kS`, `kV`, `kA`.
- PI velocity correction.
- Anti-windup and torque/current saturation.
- SI input (`m/s`) and SI feedback; raw PWM stays in the adapter.

The gains are configuration, but the control law and saturation behavior are
code-reviewed and unit-tested.

## 4. Manual Priority

The arbiter has a single rule: joystick motion outside the deadzone immediately
wins over ROS or macro commands. It must:

1. cancel the active automatic command,
2. set `/tr/joy_override = true`,
3. preserve a safe gripper state,
4. avoid a discontinuity in wheel targets.

Manual priority is not a mode that requires a network round trip. It is local to
Teensy.

## 5. Field-Centric And Heading

Field-centric uses IMU yaw with a configured mounting offset:

```text
body_vx =  cos(yaw) * field_vx + sin(yaw) * field_vy
body_vy = -sin(yaw) * field_vx + cos(yaw) * field_vy
```

Required behaviors:

- heading hold with configurable deadband,
- snap-to-angle near cardinal headings,
- 180° flip based on measured steering angle with hysteresis,
- hold-last-angle when IMU is stale,
- star-lock/passive brake behavior on a ramp,
- cosine scaling near steering saturation,
- 2D vector slew-rate limiting that preserves direction where possible.

Each behavior has a named state and an observable status. A silent fallback that
pretends the IMU is healthy is forbidden.

## 6. Velocity Discretization

Chassis velocity is integrated with a second-order discretization:

```text
p_{k+1} = p_k + 0.5 * (v_k + v_{k+1}) * dt
```

The implementation must use a monotonic timestamp and a bounded `dt`. A missed
cycle is reported; it is not hidden by a huge catch-up step.

## 7. Odometry

### SE(2) Integration

For body twist `(vx, vy, ω)` over `dt`:

```text
if |ω| > eps:
  dx = (vx*sin(ωdt) + vy*(cos(ωdt)-1)) / ω
  dy = (vx*(1-cos(ωdt)) + vy*sin(ωdt)) / ω
else:
  dx = vx*dt
  dy = vy*dt
```

The exact convention must match the selected module geometry and REP-103.

### Slip Residual

With three over-constrained wheels, compare measured module velocity vectors to
the velocity predicted by the fused body twist. A large residual raises a slip
flag and a quality score. It must not silently rewrite the raw feedback.

### IMU And Ramp

- Yaw stabilizes heading and diagnoses wheel slip.
- Pitch adds gravity compensation `kG * sin(pitch)` where applicable.
- On the ramp, use the measured incline and a documented projection factor.
- The EKF remains the final fusion owner; odometry is an input, not a second TF.

## 8. Virtual Fence

The fence is evaluated on the outer footprint projection, not the robot center.

For the Red side:

```text
x_outer <= 2500 mm
```

For the Blue side, mirror the field first. If the command would move the outer
footprint across the boundary:

1. remove only the inward velocity component,
2. preserve tangential motion when safe,
3. publish a fence-active status,
4. never teleport the pose.

Footprint dimensions and the exact outer contour are `TBD` until measured.

## 9. Failure Semantics

| Condition | Motion response |
|-----------|-----------------|
| Module stale | Zero drive, hold steering, flag unhealthy |
| IMU stale in field-centric | Hold last heading or degrade to robot-centric with status |
| Pose invalid | Stop auto navigation; manual remains available |
| Fence violation predicted | Remove inward component, report event |
| Slip above threshold | Reduce speed or stop auto; do not pretend pose is valid |

## 10. Test Fixtures

| Fixture | Purpose |
|---------|---------|
| Symmetric triangle | Sign and round-trip sanity |
| Asymmetric measured geometry | Real module placement |
| Pure translation | Angle/speed invariants |
| Pure rotation | Tangential speed invariants |
| Reverse candidate | 180° flip hysteresis |
| Saturated steering | Cosine scaling and priority |
| Ramp pitch | Gravity and projection terms |
| Slip injection | Residual and quality flags |
| Fence approach | Outer-footprint clipping |

Native fixtures must be deterministic and independent of wall-clock time.
