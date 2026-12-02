# Safety Contract

**Status:** specification. Safety behavior is not physically verified.
**Requirements:** SAF-01 … SAF-08.

## 1. Non-Negotiable Boundary

The physical E-Stop removes actuator power independently of firmware. Software
may read its status and stop commands, but software is not the safety function.

No software state may be described as making the robot safe while actuator energy
is still present.

## 1.1 CSR Matrix (Control, Safety, Responsibility)

| Control layer | Owner | Mechanism | Evidence level | Requirement |
|---------------|-------|-----------|----------------|-------------|
| Actuator power removal | Electrical/mechanical design | Hardwired E-Stop that cuts power independently of firmware | BLOCKED until physical test | SAF-01 |
| E-Stop status sensing | Firmware | Reads the sense input and zeroes commands; never removes power | Software verified in Phase 1 | SAF-01 |
| Drive zero on stale command | Firmware | Receive watchdog zeros drive output | Software verified in Phase 1 | PRO-04 |
| Steering hold on stale command | Firmware | Holds last steering angle instead of zeroing it | Software verified in Phase 1 | PRO-04 |
| Re-arm | Firmware plus operator | Requires released E-Stop, neutral stick, no critical fault, explicit operator action | Later phase | SAF-02 |
| TR-BR coordination | Operator plus field geometry | No communication path exists; coordination is geometric and procedural only | Software check exists; physical BLOCKED | SAF-07 |
| Gripper retention on actuator power loss | Mechanical design | Valve/pneumatic retention, unresolved | BLOCKED on OD-04 | SAF-08 |

Firmware is **sense-only** for E-Stop: software reads the status input and zeroes
commands, but never removes actuator power and may not claim to.

No TR-BR communication path exists: no radio, optical, or coded-signal interface
between TR and BR exists or may be added (Rule 11.11). Coordination is geometric
and operator-only. `tools/scripts/check_no_tr_br.py` is the machine check that
fails the build if such a primitive appears in source.

## 2. Safety States

| State | Entry | Outputs | Exit |
|-------|-------|---------|------|
| `BOOT` | Power on | Actuators neutral | Self-check complete |
| `HOMING` | Valid power, no fault | Limited motion, wheels lifted | All modules referenced |
| `IDLE_READY` | Homing complete, stick neutral | Drive zero, steering hold | Command |
| `MANUAL` | Joystick outside deadzone | Operator command | Neutral + timeout |
| `AUTO` | Valid ROS/macro command | Bounded command | Override/abort |
| `FAILSAFE_STOP` | Stale module/IMU/command | Drive zero, steering hold | Fault cleared + neutral |
| `ESTOP_LATCHED` | E-Stop sense active | Commands zero, re-arm latched | Physical release + neutral + re-arm |

## 3. Re-Arm

Re-arm requires all of:

1. E-Stop physically released,
2. joystick neutral,
3. no active critical fault,
4. operator confirmation action,
5. safe pose/zone confirmed where applicable.

Re-arm does not automatically start homing or motion. It returns to a known
state and requires the next explicit command.

## 4. Fault Responses

| Fault | Manual mode | Auto mode |
|-------|-------------|-----------|
| One module stale | Stop drive, hold steering, allow diagnosis | Abort auto |
| All modules stale | Stop, latch fault | Abort auto |
| IMU stale | Hold heading or robot-centric with status | Abort field-centric |
| Joystick lost | Stop drive, hold steering | Same |
| ROS stale | No effect on manual | Abort auto |
| E-Stop | Latch, zero command | Latch, abort |
| Fence predicted | Clip inward component | Abort or replan |
| Gripper timeout | Hold safe state | Abort macro |

## 5. Timing

Watchdogs use local monotonic time. Nominal values:

- slave command timeout: 120 ms,
- slave feedback stale: 150 ms,
- ROS command stale: 200–300 ms,
- IMU stale: 50–100 ms.

The exact values are configuration; the safe response is not. A timeout must be
observable with a counter and a status bit.

## 6. Rule-Level Safety

- No TR-BR communication of any kind.
- No automatic Mustika release.
- No block release outside the allowed zone.
- No more than three blocks.
- No mixed Mustika/block load.
- No autonomous motion without a valid pose and fence check.

## 7. Verification

Fault injection must cover:

- CRC corruption and truncated frames,
- UART disconnect/reconnect,
- module reboot,
- IMU stale and implausible jumps,
- E-Stop during motion,
- USB host loss during manual,
- ROS link loss during auto,
- fence approach at an angle,
- gripper power loss and pressure loss,
- tick overflow and timestamp wrap.

Each test records the observed state, output, recovery condition, and whether the
physical fixture was safe.

## 8. Open Safety Decisions

| ID | Decision | Why it blocks |
|----|----------|---------------|
| OD-04 | Gripper retention when actuator power is removed | Determines whether a held block falls |
| OD-05 | Pneumatic pressure/timing | Determines reliable hold and release |
| OD-02 | E-Stop sense pin and polarity | Required for correct status reading |

Until closed, the corresponding behavior is labeled `BLOCKED`, not `PASS`.
