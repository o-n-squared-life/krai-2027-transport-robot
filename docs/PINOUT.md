# Pinout Register

**Status:** partial. Only values marked **CONFIRMED** may be used in a
production build. Everything marked **TBD** must fail configuration validation.

This file is the software-facing register. It does not replace a schematic or
continuity test. It is **descriptive only**: the canonical pin source is
`config/robot.yaml` plus `config/schema/robot.schema.json`, and the open-decision
register for every unresolved pin is `config/README.md` § Open Pin Decisions,
cross-checked by `tools/scripts/check_pin_register.py`. This document never
overrides that source.

## 1. Verification States

| State | Meaning | Allowed in production build |
|-------|---------|-----------------------------|
| CONFIRMED | Measured, documented, and continuity-checked | Yes |
| TARGET | Chosen by the team but not yet measured | Bench only |
| TBD | Unknown or conflicting | No |
| RESERVED | Must not be reused | N/A |

## 2. Teensy 4.1

| Function | Candidate pin | State | Notes |
|----------|---------------|-------|-------|
| USB device | native USB | CONFIRMED | Reserved for micro-ROS, never debug text |
| USB host | native host | CONFIRMED | Joystick dongle |
| Debug serial | `Serial8` | TARGET | Text debug only; not control path |
| Module 1 UART | `Serial5` | TARGET | From legacy hardware contract; verify module order |
| Module 2 UART | `Serial4` | TARGET | Verify not swapped with module 3 |
| Module 3 UART | `Serial3` | TARGET | Verify not swapped with module 2 |
| IMU BNO055 SDA | TBD | TBD | I2C bus and pull-ups must be measured |
| IMU BNO055 SCL | TBD | TBD | Must not conflict with other I2C devices |
| E-Stop sense | TBD | TBD | Read-only input; physical E-Stop still owns power |
| Solenoid valve A | TBD | TBD | Valve driver polarity and safe state unknown |
| Solenoid valve B | TBD | TBD | Retention on power loss is open decision `OD-04` |
| Status LED | TBD | TBD | Color/brightness must be operator-visible |
| Buzzer | TBD | TBD | Required for no-screen operation |
| SD card | TBD | TBD | Optional logging; must not block control |

## 3. STM32F103C8 — All Modules

| Function | Pin | State | Notes |
|----------|-----|-------|-------|
| UART1 TX | `PB6` | CONFIRMED | To Teensy RX; remapped UART |
| UART1 RX | `PB7` | CONFIRMED | From Teensy TX; remapped UART |
| I2C1 | — | RESERVED | Do not use; conflicts with UART1 remap |
| AS5600 SCL | `PB10` | TARGET | I2C2, 400 kHz; verify pull-ups |
| AS5600 SDA | `PB11` | TARGET | I2C2; timeout/recovery required |
| Steering encoder A | TBD | TBD | Must support hardware timer encoder mode |
| Steering encoder B | TBD | TBD | 4x decoding required |
| Drive encoder A | `PA9` candidate | TBD | Physical installation unverified |
| Drive encoder B | `PA10` candidate | TBD | Verify timer/channel availability |
| Steering PWM | TBD | TBD | Timer channel and frequency TBD |
| Steering DIR | TBD | TBD | Direction convention per module |
| Drive PWM | TBD | TBD | Timer channel and frequency TBD |
| Drive DIR | TBD | TBD | Direction convention per module |
| Legacy reed homing | `PA8` | RESERVED | Only for fallback without AS5600 |
| Fault LED | TBD | TBD | Optional but recommended for bench |

## 4. Module Identity And Geometry

| Module | UART | Position `(x, y)` m | Steer zero | Direction | State |
|--------|------|---------------------|------------|-----------|-------|
| 1 | `Serial5` | TBD | TBD | TBD | Target |
| 2 | `Serial4` | TBD | TBD | TBD | Target |
| 3 | `Serial3` | TBD | TBD | TBD | Target |

The physical module label must be visible on the chassis. Firmware must not infer
module identity from wiring order.

## 5. Build Rule

The configuration generator performs these checks:

1. No critical field may be empty, `TBD`, or a placeholder.
2. No pin may be assigned twice for incompatible functions.
3. Every encoder pin must be backed by a documented timer/channel capability.
4. Every actuator pin must declare its safe state and power domain.
5. `PA9`/`PA10` remain bench-only until the drive encoder installation is
   verified.

For host-only tests, placeholder geometry may be used explicitly through a
`bench` profile. That profile must be named in the test output.

## 6. Required Evidence

Before changing a row from TBD to CONFIRMED, record:

- board and module serial/label,
- schematic revision or photo,
- pin-to-pad continuity result,
- measured voltage/level,
- timer/channel conflict check,
- date, operator, and test fixture.

See `docs/evidence/PIN_VERIFICATION_TEMPLATE.md`.
