# Requirements: ABU Robocon 2027 Transporter Robot

**Defined:** 2026-11-25

**Core value:** The operator can drive and operate the gripper under match interlocks with the laptop physically disconnected.

## v1 Requirements

### Platform and module control

- [ ] **PLAT-01** — Build explicit Teensy, STM32 and native PlatformIO environments. STM32 firmware fits within 64 KB flash, and the build records RAM use and available headroom.
- [ ] **PLAT-02** — Maintain centralized typed pin mappings and YAML configuration. Validation rejects unavailable timer/channel combinations and keeps hardware outputs disabled for unconfirmed required mappings.
- [ ] **PLAT-03** — Verify fixed-size control-loop state and bounded I/O under worst-case traffic. Measure steering at 500 Hz, drive at 100 Hz, and capture missed deadlines and maximum callback times, including during agent reconnect and logging.
- [ ] **LINK-01** — Exchange binary commands and telemetry on all three UARTs using one shared schema. Setpoints specify steering radians and signed wheel m/s. Feedback includes angle, velocity, cumulative drive ticks, homing/health and fault flags. Golden vectors cover both directions.
- [ ] **LINK-02** — Recover from malformed, truncated and oversized frames within a bounded parser budget. Stale, replayed, wrong-session, out-of-range or corrupt frames never refresh the watchdog. Exercise power-on, wraparound, module reboot and resynchronization.
- [ ] **LINK-03** — Bring the affected module to defined safe outputs when valid motion commands cease for 100–150 ms. The master reacts to stale, rebooted or unhomed module feedback with a verified safe chassis response. Recovery uses fresh valid state and explicit enable sequencing.
- [ ] **MOD-01** — Seed steering from a calibrated AS5600 reading at boot. Use quadrature for the fast loop with bounded absolute correction. Support an AS5600-only fallback with validated timing and reduced limits where required. Inhibit motion when no valid angle source exists.
- [ ] **MOD-02** — Control measured steering position with wrap-aware PID, feedforward, saturation and anti-windup. Verify shortest angular error, bounded output and recovery from saturation.
- [ ] **MOD-03** — Control signed wheel speed in m/s using 4× hardware timer quadrature where supported and kS/kV/kA feedforward plus PI. Test velocity reversal, encoder rollover and feedback-loss handling.
- [ ] **SAFE-01** — Read hardwired E-Stop status, latch the firmware inhibit and require neutral input, cleared faults and deliberate re-arm. The project records independent physical power-cut and retention evidence before physical acceptance.
- [ ] **DRV-01** — Drive through USBHost_t36, Teensy kinematics and all three modules from a cold boot without depending on any host computer (a laptop may be connected during development; the host-free match proof is RULE-01). Test cardinal translations, rotation, combined twists and forward/inverse kinematics round trips in REP-103.

### Gripper and operator control

- [ ] **OPS-01** — Gamepad input past the deadzone preempts onboard and host motion within one arbitration tick and publishes /tr/joy_override when connected. Stale commands or interrupted actions cannot resume on neutral or reconnect without a fresh request. Gamepad loss produces a safe motion stop.
- [ ] **GRIP-01** — Run a non-blocking Teensy FSM with configurable timings for Earth Block, Sky Block and Mustika actions. Emit timestamped transitions and terminal outcomes. Prove repeat/cancel handlers cannot repeat a solenoid action or double-count inventory.
- [ ] **GRIP-02** — Reject a fourth block and any mixed Mustika/block inventory. Constrain motion and lift outputs based on confirmed safe carry posture and ground-contact rules. Permit block release only in allowed zones. Missing mechanism evidence or an uncertain inventory inhibits affected actions.
- [ ] **GRIP-03** — Gate Mustika pickup on operator confirmation of the Sanctuary Mandate. Release only when stationary at a legal Transfer Area pose, after the operator sees BR supporting Mustika and holds R1 + Right Action continuously for at least 300 ms. Test early release, stale pose, Retry and host release requests.
- [ ] **GRIP-04** — Retry cancels navigation and macro work and resets attempt state while preserving held count and grip. Carry inventory, including an occupied/uncertain Mustika grip, continues to enforce interlocks. Pose reset requires confirmation in a Start/Retry Zone.
- [ ] **RULE-01** — Demonstrate match operation with the laptop detached, visual operator confirmation for handover, and no communication link to BR. Review all command interfaces and verify that none can bypass Teensy interlocks.

### Vision-assisted pickup

- [ ] **VIS-01** — Run vision_swerve with the real camera on the development laptop, later the onboard mini PC. Record calibration and measure detection accuracy, distance error, frame rate and latency against agreed limits.
- [ ] **VIS-02** — Publish detections and the priority target with timestamps and validity. Publish nothing derived from uncalibrated parameters, and report camera loss.
- [ ] **VIS-03** — Accept transactional gripper requests and bounded alignment velocity on the Teensy with freshness checks. Manual input, E-Stop, stale data and host loss cancel them. This brings the minimum needed part of ROS-02 forward.
- [ ] **VIS-04** — A trigger node requests pickup once per tracked target, only when the target is stable, centred, within reach, the chassis is stationary and the operator permit is satisfied. Vision never releases an object and never performs Mustika handover.

### Motion and localization

- [ ] **DRV-02** — Provide robot-centric and BNO055 field-centric drive, heading hold and snap-to-angle. Verify yaw signs and a bounded robot-centric fallback when heading becomes invalid.
- [ ] **DRV-03** — Use measured steer angle for 180° wheel reversal with hysteresis, cosine velocity scaling and hold-last-angle near zero speed. Provide star-lock with a distinct neutral state and verify actual holding behavior on the ramp.
- [ ] **DRV-04** — Combine two-dimensional, load-aware slew limits with second-order chassis velocity discretization. Verify diagonal commands share the same acceleration envelope and combined translation/rotation remains within requested constraints.
- [ ] **ODOM-01** — Estimate body motion from all three measured wheel displacements and module angles, integrate via the SE(2) exponential, and use calibrated BNO055 samples for onboard heading support. Verify loss/reboot of tick streams cannot jump pose.
- [ ] **ODOM-02** — Compute a slip residual using the overdetermined wheel vector model. Use timestamp alignment and sensor health to qualify residuals and inflate uncertainty or inhibit pose-dependent assists when needed.
- [ ] **ODOM-03** — Expose timestamped range observations and validity via an optional sensor interface. Verify wheel/IMU localization and base driving operate with no ToF or LiDAR attached.

### Field planning and tracking

- [ ] **NAV-01** — Select red or blue on the Teensy while stopped. Mirror canonical red field geometry in metres with x′ = 11.000 − x, y′ = y and yaw′ = wrap(π − yaw). Mirror route heading, side constraints and start/retry zones consistently.
- [ ] **NAV-02** — Enforce the Transfer Area boundary on the projected envelope of chassis, gripper and load, including commanded rotation, permitted mechanism motion, stopping distance and pose uncertainty. At the applicable boundary enforce red max(x) ≤ 2.500 m and blue min(x) ≥ 8.500 m. Test rotated, extended, carried and stale-pose cases.
- [ ] **NAV-03** — Smooth waypoint paths and profile speed with acceleration and stopping limits. Preserve a straight, heading-locked segment on the exposed 3.500 × 1.000 m ramp and verify footprint clearance through entry and exit on both sides.
- [ ] **NAV-04** — Track routes with onboard holonomic Pure Pursuit and transition to terminal Go-To-Pose PID. A timeout, stale pose, Retry or manual override cancels or safely stops an active tracker. Test lateral tracking, terminal tolerance and host-free operation.
- [ ] **NAV-05** — Apply calibrated gravity compensation proportional to kG × sin(pitch) with the uphill direction resolved into the body frame. Bound its authority and gate it on valid IMU data and ramp state. Verify signs in ascent, descent and rotated headings at approximately 9.7°.

- [ ] **NAV-06** — Run operator-triggered onboard macros that sequence route segments and Earth, Sky or Mustika FSM requests. Report progress and terminal outcomes and cancel pending steps on override, Retry or fault. Mustika release remains a separate local operator action.

### ROS 2 integration

- [ ] **ROS-01** — Build a Humble Distrobox bring-up using the micro-ROS serial agent via host uucp access. Connect and reconnect boundedly while preserving manual control. Publish IMU, odometry, module status, override and gripper events with documented QoS and timestamps.
- [ ] **ROS-02** — Route /cmd_vel and transactional gripper commands through the Teensy authority and freshness checks. Test USB removal during manual, host motion and host gripper requests. Manual work continues, host motion stops, and the FSM applies its local cancellation/hold policy.
- [ ] **ROS-03** — Visualize the robot in RViz2 and record/replay rosbag2. Verify the raw /odom launch profile and the optional wheel/IMU EKF profile each expose one /odom publisher. When enabled, the EKF alone publishes odom → base_footprint. Vet sensor axes and covariance against the ROS frame tree.

### Pit tooling and verification

- [ ] **TOOL-01** — Tune steering and drive in an offline single-file Web Serial tool. Plot setpoint, response and control output and export validated gains. Explicit arming, timeout and bounded commands constrain maintenance mode. Disconnect and match-mode entry end its authority.
- [ ] **TOOL-02** — Calibrate AS5600 zero and effective wheel diameter from measurements. Export per-module YAML accepted by the same firmware configuration generator and verify round-trip units and ranges.
- [ ] **TOOL-03** — Visualize mirrored field paths, ramp straight segments, velocity profiles and Pure Pursuit behavior in an offline single-file tool using the deployed field configuration schema.
- [ ] **TOOL-04** — Exercise gripper outputs in an offline pit tool with timed commands, explicit arming and local interlocks. Review timestamped event markers and export validated actuation timings.
- [ ] **TOOL-05** — Analyze Teensy SD logs and rosbag2 recordings using documented versioned fields for command source, measured response, pose, faults and gripper events. Demonstrate a common diagnostic plot from both fixtures and bound firmware log work under load.
- [ ] **VER-01** — Record pio run and pio test -e native results and Humble colcon build/test results. Capture native regressions and simulation evidence for field, override and fault cases. After software gates pass, deliver operator-run bench/floor acceptance steps and record physical results separately.

## v2 Requirements

- Time-parameterized feedforward with Frenet PID or Nav2 MPPI Omni through the existing command boundary.
- Optional ToF/2D LiDAR localization.

## Out of Scope

- TR–BR signalling, prototype compatibility, mechanical/electrical design and automated board programming.

## Traceability

| Requirement | Phase | Status |
|---|---|---|
| PLAT-01 | Phase 1 | Pending |
| PLAT-02 | Phase 1 | Pending |
| PLAT-03 | Phase 7 | Pending |
| LINK-01 | Phase 1 | Pending |
| LINK-02 | Phase 1 | Pending |
| LINK-03 | Phase 1 | Pending |
| MOD-01 | Phase 1 | Pending |
| MOD-02 | Phase 1 | Pending |
| MOD-03 | Phase 1 | Pending |
| SAFE-01 | Phase 1 | Pending |
| DRV-01 | Phase 1 | Pending |
| OPS-01 | Phase 2 | Pending |
| GRIP-01 | Phase 2 | Pending |
| GRIP-02 | Phase 2 | Pending |
| GRIP-03 | Phase 2 | Pending |
| GRIP-04 | Phase 2 | Pending |
| RULE-01 | Phase 7 | Pending |
| VIS-01 | Phase 3 | Pending |
| VIS-02 | Phase 3 | Pending |
| VIS-03 | Phase 3 | Pending |
| VIS-04 | Phase 3 | Pending |
| DRV-02 | Phase 4 | Pending |
| DRV-03 | Phase 4 | Pending |
| DRV-04 | Phase 4 | Pending |
| ODOM-01 | Phase 4 | Pending |
| ODOM-02 | Phase 4 | Pending |
| ODOM-03 | Phase 4 | Pending |
| NAV-01 | Phase 5 | Pending |
| NAV-02 | Phase 5 | Pending |
| NAV-03 | Phase 5 | Pending |
| NAV-04 | Phase 5 | Pending |
| NAV-05 | Phase 5 | Pending |
| NAV-06 | Phase 5 | Pending |
| ROS-01 | Phase 6 | Pending |
| ROS-02 | Phase 6 | Pending |
| ROS-03 | Phase 6 | Pending |
| TOOL-01 | Phase 7 | Pending |
| TOOL-02 | Phase 7 | Pending |
| TOOL-03 | Phase 7 | Pending |
| TOOL-04 | Phase 7 | Pending |
| TOOL-05 | Phase 7 | Pending |
| VER-01 | Phase 7 | Pending |
