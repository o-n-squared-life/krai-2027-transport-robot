# Architecture

**Status:** specification. No firmware or ROS 2 behavior is validated yet.
**Requirements:** FND-01, FND-04, MOT-05, ROS-04, INT-04.

## Purpose

Architecture ini menjaga tiga sifat yang tidak boleh saling mengorbankan:

1. Jalur manual dan keselamatan tetap hidup tanpa host.
2. Logika robot dapat diuji di PC tanpa board, ROS 2, atau hardware.
3. Komponen dapat dipindahkan dari laptop ke SBC tanpa mengubah domain atau wire
   contract.

## System Context

```text
Operator joystick ──USB Host──> Teensy 4.1
                                   │
                                   ├── I2C ──> BNO055
                                   ├── GPIO ─> E-Stop sense (read-only)
                                   ├── GPIO/PWM ─> solenoid/pneumatic valves
                                   ├── UART5 ──> Module 1 STM32
                                   ├── UART4 ──> Module 2 STM32
                                   ├── UART3 ──> Module 3 STM32
                                   └── USB Device ──> optional micro-ROS host

Host laptop/SBC ──micro_ros_agent──> /cmd_vel, /wheel/odom, /imu/data, status
                                      │
                                      └── EKF owns odom -> base_footprint
```

The host is an observer/commander, not a required part of the manual control
path. USB Host joystick and USB Device micro-ROS use separate USB roles; losing
either must not block the other.

## Layering

```text
┌──────────────────────────────────────────────┐
│ Application: mission, operator workflow      │
├──────────────────────────────────────────────┤
│ Domain: kinematics, odometry, control,       │
│         field geometry, safety policy, FSM   │
├──────────────────────────────────────────────┤
│ Ports: Clock, Joystick, Imu, Encoder,        │
│        AbsoluteAngle, Motor, Valve, Link     │
├──────────────────────────────────────────────┤
│ Adapters: Teensy, STM32, micro-ROS, WebSerial│
└──────────────────────────────────────────────┘
```

### Dependency Rules

- `shared/` contains portable C++ and must not include Arduino, STM32 HAL,
  micro-ROS, ROS 2, or board headers.
- Domain code receives time, sensor samples, and commands through interfaces.
- A board adapter may include both a domain header and its vendor SDK.
- ROS 2 nodes adapt domain results to messages; they do not reimplement
  kinematics or safety policy.
- No allocation, exceptions, RTTI, or blocking waits on the control path.
- Containers are fixed-capacity and constructed during initialization.

## Repository Responsibilities

| Path | Owns | Must not own |
|------|------|--------------|
| `master/` | Teensy scheduling, USB joystick, IMU, UART manager, valve outputs, status LEDs | Duplicate kinematics or ROS-specific math |
| `slave/` | STM32 encoder capture, AS5600, motor outputs, local control loop | Chassis-level navigation or mission logic |
| `shared/` | Units, protocol codec, kinematics, odometry, control laws, field geometry, pure utilities | Board headers, global hardware singletons |
| `config/` | Canonical YAML, schema, generated headers | Hand-edited generated files |
| `bench/` | Host simulator, loopback endpoint, fault injection | Production control behavior |
| `ros2_ws/src/` | Interfaces, description, localization, navigation, gripper, mission adapters | Direct hardware pin definitions |
| `tools/` | Offline tuning/calibration/analysis | A required runtime dependency |
| `docs/` | Contracts, ADRs, operations, evidence | Claims unsupported by measurements |

## Control Scheduling

| Loop | Nominal rate | Owns |
|------|--------------|------|
| Slave steering | 500 Hz | Angle estimation, position control, watchdog |
| Slave drive | 100 Hz | Velocity estimation, feedforward + PI, watchdog |
| Master control | 100 Hz | Joystick/IMU sampling, kinematics, module commands, FSM |
| Master status/telemetry | 20–50 Hz | Non-critical status, diagnostics, micro-ROS spin |
| ROS 2 navigation | 10–20 Hz | Global path, local command, EKF output |

The final frequencies are configuration values and must be validated against
measured jitter. A missed deadline is observable; it must not be hidden by a
blocking catch-up loop.

## Data Ownership

| Data | Producer | Consumer | Notes |
|------|----------|----------|-------|
| Joystick axes/buttons | USB Host adapter | Manual policy, gripper FSM | Highest control priority |
| `Twist2` body command | Manual/ROS arbiter | Kinematics | Manual wins outside deadzone |
| Module command | Kinematics | UART manager | SI units, timestamped |
| Module feedback | Slave | Odometry, health monitor | Angle, speed, ticks, fault |
| Wheel odometry | Master or localization adapter | EKF | No TF publication |
| IMU sample | BNO055 adapter | Heading support, EKF input | Staleness exposed |
| `odom -> base_footprint` | `ekf_filter_node` | RViz2/Nav2 | Exclusive ownership |
| Gripper state | Gripper FSM | LEDs, ROS status, mission | Retry-visible |

## Safety Boundary

The hardwired E-Stop removes actuator power outside software. Firmware can only:

- read the E-Stop sense pin,
- stop software commands,
- latch a re-arm requirement,
- report the condition,
- verify that outputs are neutral before allowing motion.

Software must never claim that it can replace the physical E-Stop. The
pneumatic retention behavior during power loss is an open mechanical decision
(`OD-04`).

## Deployment Model

### Bench

Host tests and a simulated two-endpoint link prove protocol and control laws
before hardware is connected. Board builds are compile-only until explicitly
authorized for upload.

### Robot With Laptop

The laptop runs `micro_ros_agent`, RViz2, rosbag2, and optional EKF/Nav2 inside
the Distrobox. Removing USB must only remove host functions.

### Future SBC

The same ROS 2 packages run on the SBC. The critical path remains on Teensy, so
an SBC reboot cannot remove manual control.

## Architecture Tests

- Domain library builds with host compiler and no vendor SDK.
- Static checks reject forbidden calls in control-path source.
- Protocol golden vectors are shared by host tests and firmware.
- TF ownership is checked by launch/test configuration.
- A dependency graph check prevents `shared/` from including board headers.

## Related Contracts

- Hardware and measured values: `HARDWARE.md`, `PINOUT.md`
- Wire format: `PROTOCOL.md`
- Motion and odometry: `MOTION.md`
- ROS 2 boundary: `ROS2_INTERFACES.md`
- Safety behavior: `SAFETY.md`
