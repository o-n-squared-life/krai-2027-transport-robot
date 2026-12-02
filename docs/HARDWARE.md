# Hardware Contract

**Status:** target specification. No physical measurements have been supplied yet.

## 1. Controllers

| Role | Part | Constraints |
|------|------|-------------|
| Master | Teensy 4.1 | USB Host joystick, USB Device micro-ROS, I2C IMU, 3 UARTs, valve GPIO |
| Slave ×3 | STM32F103C8 | 64 KB flash limit, 3.3 V UART, hardware timers, I2C2 AS5600 |

No board is flashed by build or test commands. Upload requires a separate,
explicit authorization with board identity and physical safety conditions.

## 2. Swerve Module

Each module contains:

- one steering motor with position feedback,
- one drive motor with quadrature encoder,
- one AS5600 absolute steering sensor,
- steering and drive power stages.

The final pinout is in `PINOUT.md`. The final geometry is measured from the
center of rotation to each tire contact patch; it is not inferred from a drawing.

## 3. Sensor Strategy

### Steering: AS5600 + Quadrature

| Mode | Use | Exit condition |
|------|-----|----------------|
| Hybrid | Absolute zero plus fast incremental tracking | Sensor disagreement or I2C timeout |
| AS5600-only | Initial bring-up and recovery | Encoder becomes healthy |
| Encoder-only | After a verified homing reference | Reboot or explicit re-home |
| Fault-stop | Neither source trustworthy | Operator re-arm |

The hybrid estimator must expose which source is active and how large the
disagreement is. A silent blend that hides a failing sensor is not acceptable.

### Drive: Quadrature 4x

Preferred capture is a hardware timer in encoder mode with 4x decoding. If the
final pins cannot support that, the fallback must be explicit, measured, and
documented; it must not silently degrade to x1 polling.

## 4. IMU

BNO055 provides yaw, yaw rate, roll, and pitch over I2C. The driver must expose:

- sample timestamp and staleness,
- calibration status,
- axis/sign configuration,
- read error and recovery count.

The IMU is not assumed to be mounted at the rotation center without measurement.
Its frame is defined in URDF and TF, not guessed in code.

## 5. Gripper

Solenoid/pneumatic valves are controlled directly by Teensy. The software model
is a logical gripper action, not a raw valve pin:

```text
requested action -> interlock -> timed profile -> valve outputs -> state
```

The physical design must define:

- valve normally closed/open behavior,
- retained air volume or accumulator,
- what happens when actuator power is removed,
- minimum pressure for carrying a block,
- manual emergency release, if any.

These are safety decisions, not tuning parameters. `OD-04` remains open until the
mechanical design and a power-loss test provide evidence.

## 6. Geometry And Calibration

Required measurements:

| Parameter | Symbol | Method | Status |
|-----------|--------|--------|--------|
| Module positions | `(x_i, y_i)` | Center of rotation to contact patch | TBD |
| Wheel effective diameter | `D_w` | Loaded straight-line push/roll test | TBD |
| Drive ticks per wheel revolution | `N_d` | Encoder count over multiple turns | TBD |
| Steering ticks per revolution | `N_s` | Encoder count over multiple turns | TBD |
| AS5600 zero offset | `alpha_0,i` | Jig with wheel aligned to +x | TBD |
| Steering direction | `s_i` | Command +alpha, observe CCW from top | TBD |
| Drive direction | `d_i` | Command +speed, observe +x motion | TBD |

Calibration output is a versioned configuration artifact with operator, date,
fixture, and raw measurements. A value without this metadata is not production
ready.

## 7. Power And E-Stop

- The E-Stop is hardwired to remove actuator power.
- Firmware reads a status input; it does not implement the safety function.
- The input must be debounced and its active level verified.
- Loss of logic power must not cause an actuator command that violates the
  mechanical safe state.
- Motor power and logic power domains must be documented before bench testing.

## 8. Open Hardware Decisions

| ID | Decision | Blocking |
|----|----------|----------|
| OD-01 | Final module coordinates and orientation | Kinematics, URDF |
| OD-02 | Final pins, timer channels, valves, E-Stop sense | Production build |
| OD-03 | Gear ratios, ticks/rev, wheel diameter | Drive control, odometry |
| OD-04 | Pneumatic retention on power loss | Safety case, match readiness |
| OD-05 | Pneumatic pressure and actuation timing | Gripper FSM |

## 9. Bench Preconditions

Before any motion test:

1. Wheels are lifted clear of the floor.
2. The physical E-Stop is within reach and tested.
3. Board/module identity is confirmed.
4. Pin mapping is marked CONFIRMED or the test is explicitly bench-only.
5. Current limits and fuse ratings are known.
6. A second person is present for first power-on.

No instruction in this repository authorizes skipping these conditions.
