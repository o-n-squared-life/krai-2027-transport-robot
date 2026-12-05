# ABU Robocon 2027 Transporter Robot

## What This Is

Greenfield software and firmware for a semi-autonomous three-wheel swerve Transporter Robot in ABU Robocon 2027 V1.1, *The Pursuit of Mustika Nusantara*. The match operator drives, runs semi-automatic assists, and handles Earth Blocks, Sky Blocks, and Mustika using a gamepad. Developers use a detachable ROS 2 Humble laptop and offline pit tools for commissioning and analysis.

## Core Value

The operator can drive and operate the gripper under match interlocks with the laptop physically disconnected.

The laptop-free condition is the end target. An onboard mini PC is planned; development uses a laptop for now.

## Requirements

### Validated

None yet. The workspace is at the planning and scaffolding stage.

### Active

- [ ] Standalone Teensy authority, closed-loop module control, and a shared binary UART contract.
- [ ] Gripper interlocks, manual preemption, Retry, and physical E-Stop status handling.
- [ ] Vision-assisted block pickup that only requests actions from the Teensy.
- [ ] Field-centric motion, wheel/IMU odometry, ramp control, and onboard path tracking.
- [ ] Optional ROS 2 visualization, logging and EKF, plus offline tuning and calibration tools.

See [REQUIREMENTS.md](REQUIREMENTS.md).

### Out of Scope

- TR–BR communications in any medium under Rule 11.11.
- Electrical and mechanical design, prototype migration, and automatic flashing. The onboard mini PC is planned (laptop used for now); its hardware selection and mounting are outside the software scope.
- Production Nav2 MPPI, Frenet tracking, and ToF/LiDAR-dependent localization in v1.

## Architecture

| Boundary | Ownership |
|---|---|
| Teensy 4.1 | Owns USBHost_t36 input, command arbitration, BNO055, swerve and field control, onboard pose, grasp and carry state, and direct solenoid I/O. Dispatches independent setpoints on three hardware UARTs. |
| Three STM32F103C8 boards | Run one common image with per-module configuration. Each owns steer/drive feedback, local control loops, and watchdog outputs. Use hardware timer 4× quadrature with wrap extension where verified alternate functions permit it. |
| Shared C++ libraries | Fixed-size control, math, motion and policy run through the same interfaces in native tests and firmware. Board adapters own clocks, interrupts and peripherals. One UART header owns message schema, units and limits. |
| ROS 2 Humble | Laptop runs the micro-ROS serial agent, RViz2 and rosbag2. Host velocity and gripper commands are requests to the Teensy. The raw profile remaps wheel odometry to /odom. The optional EKF profile uses /wheel/odom and /imu/data, publishes filtered /odom, and exclusively owns odom → base_footprint when enabled. URDF supplies robot link transforms. |
| Pit tools | Offline Web Serial pages use an explicitly armed maintenance session with bounded commands and timeout. Exported tuning goes through the same configuration validation as hand-edited YAML. |

## Firmware data flow

1. Sample gamepad, timestamped module feedback, IMU and mechanism evidence. Command arbitration selects manual, onboard assist, or explicitly enabled live host control. Gamepad input past the deadzone cancels active automation on the next arbitration tick. E-Stop, link validity, mechanism and field interlocks constrain every source.
2. Apply heading and load-aware limits, discretize the body twist, and calculate three wheel vectors against measured module geometry. Optimize each against its measured steering angle and send SI setpoints. Each module coherently samples encoders and applies its own PID/PI control and output limits.
3. Integrate wheel motion and onboard IMU heading as an SE(2) estimate with validity and uncertainty. Field paths and gripper permissions consume the onboard estimate and current mechanism/load envelope. ROS data transfer uses bounded work and never stalls the standalone loop.

## Constraints

- **Physical platform.** PlatformIO C++/Arduino on Teensy and STM32, with a 64 KB flash limit per STM32. Host is Arch Linux with Ubuntu 22.04/ROS 2 Humble in Distrobox and serial access via uucp. USB Device serial is reserved for micro-ROS in match firmware.
- **Real time.** No delay(), Arduino String, or dynamic heap allocation or deallocation in the control loops. Use a monotonic clock, bounded queues, and measured worst-case loop timing under I/O load. Initial steering and drive rates are 500 Hz and 100 Hz respectively, subject to timing verification.
- **Frames and units.** REP-103 body axes are +x forward, +y left and +z up. Positive yaw is counterclockwise about +z. Internal geometry, speeds and angles use metres, m/s and radians. Field drawing dimensions enter configuration with explicit unit conversion.
- **Competition.** The laptop is detachable (Rule 11.8). The E-Stop hardwired actuator power cut is independent of software (Rule 12.2). Firmware reads its status, inhibits outputs and requires deliberate re-arm. Preserve the Rule 11.11 communications prohibition and verify carrying, handover, Retry and dynamic field-envelope restrictions on both sides.
- **Hardware mapping.** Centralize pin assignments by board and module with explicit TBD values. Unresolved pins permit native verification and must leave affected embedded outputs disabled. Verify peripheral mux and timer allocation, measured module positions, steering zero, encoder scale, mechanism retention on loss of power, and footprint before enabling relevant hardware operation.
- **Verification.** Check target builds with pio run, native tests with pio test -e native, and ROS host builds/tests in Humble Distrobox. Record tool version, directories, exit status, flash/RAM and timing measurements. Physical acceptance requires operator execution after passing software gates, with wheels lifted for initial actuator tests and the hardwired E-Stop in reach.

## Key Decisions

| Decision | Rationale | Outcome |
|---|---|---|
| Versioned binary UART for operation and bench commands | A bounded COBS frame with CRC-16 and explicit fixed-width little-endian serialization gives a fresh contract with deterministic resynchronization. Use a boot/session identifier, sequence checks, and a candidate 120 ms drive watchdog refreshed only by accepted current-session motion frames. Specify CRC parameters and byte-level vectors in Phase 1. | Proposed |
| Local match tracker with optional host adapters | Onboard paths and terminal pose control remain available on USB loss. Host navigation can use the same velocity boundary when enabled. | Proposed |
| Root PlatformIO manifest with separate Teensy, STM32 and native environments | Shared libraries and tests exercise the production code with board-specific adapters selected at build time. | Proposed |
| Versioned YAML with deterministic generation for firmware | Keep hardware mapping, field geometry, control gains and gripper profiles in one source of truth. Generate typed firmware constants and ROS parameters where consumed, with range and cross-field checks. | Proposed |
| Feedback-based lift safety | The owner confirmed lift feedback is TBD. Define an interface for calibrated position and sample validity. Timing can detect a failed transition, while a verified carry position is required for loaded transit. | Feedback interface confirmed, sensor TBD |

The brief defines this clean-slate project's software scope. The existing documents supply competition, field, hardware and functional references. The new binary UART and closed-loop drive requirement supersede the historical hybrid UART and open-loop transition in the planning baseline. Field and operator references are [handover and field logic](../docs/HANDOVER_AND_FIELD_LOGIC.md) and [operator controls](../docs/OPERATOR_UX.md).

## Repository structure

| Path | Planned contents |
|---|---|
| platformio.ini | Phase 1 build manifest with teensy_master, stm32_module and native environments. |
| [firmware/teensy-master/](../firmware/teensy-master/) | Scheduling, authority, Teensy HAL, field controller, gripper and micro-ROS bridge. |
| [firmware/stm32-module/](../firmware/stm32-module/) | Module application, timer drivers, sensor adapters and watchdog. |
| [libraries/tr_control/](../libraries/tr_control/) | Portable control, kinematics, odometry, field constraints, tracking and gripper policy. |
| [libraries/tr_uart/](../libraries/tr_uart/) | Shared protocol header, codec, frame parser and test vectors' schema. |
| [config/](../config/) | Hardware, control, field and gripper YAML inputs. |
| [ros2_ws/src/](../ros2_ws/src/) | Planned tr_interfaces, tr_description, tr_bringup, tr_localization, tr_navigation and tr_mission packages. |
| [tools/](../tools/) | Web Serial pages, calibration/configuration utilities and log analysis. |
| [tests/](../tests/) | Native unit tests, deterministic fixtures, and simulated system tests. |

## Evolution

At each phase transition, update validated requirements, decisions and current status using recorded evidence. Review scope and constraints at each milestone.

*Last updated 2026-11-25 during project initialization.*
