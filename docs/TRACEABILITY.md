# Traceability

**Status:** initial mapping. Status is `Pending` unless an evidence row exists in
`docs/VERIFICATION.md`.

## 1. Requirement To Phase

| Phase | Requirements |
|-------|--------------|
| 1 | FND-01 … FND-04, SAF-01, SAF-07, PRO-01 … PRO-06 |
| 2 | SLV-01 … SLV-07, SAF-03, SAF-08 |
| 3 | MOT-01 … MOT-08, SAF-04, SAF-05 |
| 4 | MOT-09, MOT-10, ODO-01 … ODO-05, NAV-01, NAV-02, SAF-06 |
| 5 | GRP-01 … GRP-07, SAF-02, SAF-08 |
| 6 | ROS-01 … ROS-07 |
| 7 | NAV-03 … NAV-07 |
| 8 | TUL-01 … TUL-05 |
| 9 | INT-01 … INT-04, SAF-06, SAF-08 |

## 2. Requirement To Contract

| Requirement group | Primary document |
|-------------------|------------------|
| FND-01 | `ARCHITECTURE.md`, `DEVELOPMENT.md` |
| FND-02 | `CONFIGURATION.md` |
| FND-03 | `PINOUT.md`, `CONFIGURATION.md` |
| FND-04 | `ARCHITECTURE.md` |
| PRO-01 | `PROTOCOL.md` |
| PRO-02 | `PROTOCOL.md` |
| PRO-03 | `PROTOCOL.md` |
| PRO-04 | `PROTOCOL.md`, `SAFETY.md` |
| PRO-05 | `PROTOCOL.md` |
| PRO-06 | `PROTOCOL.md`, `TOOLING.md` |
| SLV-01 | `HARDWARE.md`, `PINOUT.md` |
| SLV-02 | `PINOUT.md`, `HARDWARE.md` |
| SLV-03 | `HARDWARE.md` |
| SLV-04 | `HARDWARE.md` |
| SLV-05 | `MOTION.md` |
| SLV-06 | `MOTION.md` |
| SLV-07 | `MOTION.md` |
| MOT-01 | `MOTION.md`, `OPERATIONS.md` |
| MOT-02 | `HARDWARE.md`, `ROS2_INTERFACES.md` |
| MOT-03 | `MOTION.md` |
| MOT-04 | `ARCHITECTURE.md`, `PROTOCOL.md` |
| MOT-05 | `ARCHITECTURE.md` |
| MOT-06 | `MOTION.md`, `SAFETY.md` |
| MOT-07 | `ARCHITECTURE.md`, `SAFETY.md` |
| MOT-08 | `OPERATIONS.md` |
| MOT-09 | `MOTION.md` |
| MOT-10 | `MOTION.md` |
| ODO-01 | `MOTION.md` |
| ODO-02 | `MOTION.md` |
| ODO-03 | `MOTION.md`, `ROS2_INTERFACES.md` |
| ODO-04 | `MOTION.md` |
| ODO-05 | `ROS2_INTERFACES.md` |
| NAV-01 | `NAVIGATION.md` |
| NAV-02 | `NAVIGATION.md` |
| NAV-03 | `NAVIGATION.md` |
| NAV-04 | `NAVIGATION.md` |
| NAV-05 | `NAVIGATION.md` |
| NAV-06 | `NAVIGATION.md` |
| NAV-07 | `NAVIGATION.md` |
| GRP-01 | `GRIPPER.md` |
| GRP-02 | `GRIPPER.md` |
| GRP-03 | `GRIPPER.md` |
| GRP-04 | `GRIPPER.md` |
| GRP-05 | `GRIPPER.md`, `NAVIGATION.md` |
| GRP-06 | `GRIPPER.md` |
| GRP-07 | `GRIPPER.md` |
| SAF-01 | `SAFETY.md` |
| SAF-02 | `SAFETY.md` |
| SAF-03 | `SAFETY.md` |
| SAF-04 | `SAFETY.md` |
| SAF-05 | `SAFETY.md` |
| SAF-06 | `VERIFICATION.md` |
| SAF-07 | `SAFETY.md`, `NAVIGATION.md` |
| SAF-08 | `GRIPPER.md`, `HARDWARE.md` |
| ROS-01 | `ROS2_INTERFACES.md` |
| ROS-02 | `ROS2_INTERFACES.md` |
| ROS-03 | `ROS2_INTERFACES.md` |
| ROS-04 | `ROS2_INTERFACES.md` |
| ROS-05 | `ROS2_INTERFACES.md` |
| ROS-06 | `ROS2_INTERFACES.md` |
| ROS-07 | `ROS2_INTERFACES.md` |
| TUL-01 | `TOOLING.md` |
| TUL-02 | `CONFIGURATION.md`, `TOOLING.md` |
| TUL-03 | `TOOLING.md` |
| TUL-04 | `TOOLING.md` |
| TUL-05 | `TOOLING.md` |
| INT-01 | `VERIFICATION.md`, `OPERATIONS.md` |
| INT-02 | `VERIFICATION.md`, `OPERATIONS.md` |
| INT-03 | `VERIFICATION.md`, `OPERATIONS.md` |
| INT-04 | `VERIFICATION.md` |

## 3. Phase To Evidence

| Phase | Software evidence | Physical evidence |
|-------|-------------------|-------------------|
| 1 | Native build/test; configuration guard and determinism; firmware bench compile; ROS 2 workspace build; pin register; no-TR-BR check; protocol golden vectors and fault injection | BLOCKED (loopback + bench pending hardware) |
| 2 | Control-law tests; flash size | Lift test per module |
| 3 | Kinematics/override tests | Three modules lifted + manual |
| 4 | Odometry/fence fixtures | Push test, ramp, floor |
| 5 | FSM/interlock tests | Valve/gripper bench |
| 6 | colcon, QoS, TF, replay | Reconnect on robot |
| 7 | Path/tracker simulation | Field path |
| 8 | Tool round-trip tests | Pit usability test |
| 9 | Fault matrix, endurance | Match rehearsal |

## 4. Open Decision Links

| ID | Document/anchor |
|----|-----------------|
| OD-01 | `PROJECT.md` Open Decisions; `HARDWARE.md` §6 |
| OD-02 | `PINOUT.md`; `SAFETY.md` §8 |
| OD-03 | `HARDWARE.md` §6 |
| OD-04 | `GRIPPER.md` §8; `SAFETY.md` §8 |
| OD-05 | `GRIPPER.md` §8 |
| OD-06 | `.planning/PROJECT.md` |

## 5. Coverage Check

| Check | Result |
|-------|--------|
| v1 requirements | 70 |
| Requirements mapped to a phase | 70 |
| Requirements mapped to a contract | 70 |
| Unmapped | 0 |
| Physical evidence | 0 |
