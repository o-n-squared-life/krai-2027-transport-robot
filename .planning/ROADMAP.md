# Roadmap: ABU Robocon 2027 Transporter Robot

## Overview

Deliver an end-to-end manual drive slice, add standalone carry, then vision-assisted pickup, motion assists, onboard navigation, detachable ROS tooling and pit workflows. Native and simulated checks can run before hardware arrives. A physical gate is BLOCKED wherever necessary hardware evidence is missing.

## Phases

- [ ] **Phase 1 | Standalone manual drive** — Prove Teensy-to-module driving, independent of the laptop.
- [ ] **Phase 2 | Carry and operator control** — Pick, carry, release and Retry under local interlocks.
- [ ] **Phase 3 | Vision-assisted pickup** — Detect blocks on the host and request gripper pickup through Teensy interlocks.
- [ ] **Phase 4 | Assisted driving and localization** — Add field-centric control and a qualified onboard pose.
- [ ] **Phase 5 | Onboard field navigation** — Track mirrored routes and protect the ramp and Transfer Area.
- [ ] **Phase 6 | Detachable ROS 2** — Add host observation, optional EKF and bounded command requests.
- [ ] **Phase 7 | Pit tooling and match acceptance** — Calibrate, tune, replay and verify the complete system.

**Host during development:** a laptop may stay connected for development and monitoring. The target configuration replaces it with an onboard mini PC. The Teensy still drives from the gamepad without either computer; the recorded host-free proof belongs to final match acceptance (Phase 7).

### Phase 1: Standalone manual drive

**Goal:** Drive all three modules from the Teensy and gamepad without booting a host.

**Mode:** mvp

**Depends on:** Nothing.

**Requirements:** PLAT-01, PLAT-02, LINK-01, LINK-02, LINK-03, MOD-01, MOD-02, MOD-03, SAFE-01, DRV-01

**Success Criteria** (what must be TRUE):

1. The same native-tested control logic builds for Teensy and STM32. The STM32 image fits 64 KB flash, and validation identifies unresolved pin mappings and leaves affected outputs disabled.
2. Three endpoints exchange SI setpoints and timestamped feedback using the shared binary schema. Frame corruption, link loss and reboot tests verify parser recovery and the 100–150 ms watchdog response.
3. Steering and drive tests cover absolute zeroing, fallback, encoder rollover, saturation and signed velocity feedback. Simulated and measured directions use REP-103 with per-module signs in config.
4. After software validation, a wheels-up operator check shows gamepad motion (a laptop may be connected for monitoring), E-Stop power cut, and inhibited restart until deliberate re-arm.

**Plans:** 1/4 plans executed

**Wave 1**
- [x] 01-01-PLAN.md — Prove the native drive tracer and establish both target builds.

**Wave 2** *(blocked on Wave 1 completion)*
- [ ] 01-02-PLAN.md — Validate configuration, motion math, and link recovery.

**Wave 3** *(blocked on Wave 2 completion)*
- [ ] 01-03-PLAN.md — Verify steering and drive feedback control and fault containment.

**Wave 4** *(blocked on Wave 3 completion)*
- [ ] 01-04-PLAN.md — Integrate all three modules, enforce E-Stop and deliberate re-arm, and collect separate operator evidence.

### Phase 2: Carry and operator control

**Goal:** Give the operator local control of pickup, carry, handover and Retry on the Teensy.

**Mode:** mvp

**Depends on:** Phase 1.

**Requirements:** OPS-01, GRIP-01, GRIP-02, GRIP-03, GRIP-04

**Success Criteria** (what must be TRUE):

1. A simulated operator can pick up Earth and Sky Blocks under the three-block cap. Concurrent commands, duplicate transactions, absent or stale lift feedback and uncertain inventory preserve the appropriate interlocks.
2. Simulated Mustika handover requires a stationary legal pose and a continuous 300 ms operator chord after visual confirmation. Retry preserves physically held objects, resets attempt state and cancels active commands. Validate legal-pose behavior with fixtures here and integrate live pose in Phase 5.
3. Manual input preempts onboard or host requests on the next arbitration tick. Gamepad loss stops motion. Neutral input and reconnect cannot silently restart cancelled work.
4. Operator-run gripper acceptance measures safe carry clearance and verifies feedback, solenoid behavior and load retention on fault or power loss. Missing evidence blocks loaded movement acceptance.

**Plans:** TBD

### Phase 3: Vision-assisted pickup

**Goal:** Use the existing [vision_swerve](https://github.com/o-n-squared-life/vision-swerve-robot) package to find blocks and request gripper pickup, with the Teensy keeping the final decision.

**Mode:** mvp

**Depends on:** Phase 2.

**Requirements:** VIS-01, VIS-02, VIS-03, VIS-04

**Success Criteria** (what must be TRUE):

1. With the real camera and recorded calibration (HSV, field ROI, focal length, camera mount), detection accuracy, distance error, frame rate and latency are measured against agreed limits. Limits are TBD.
2. The Teensy accepts host gripper requests and slow alignment velocity only while fresh and permitted. Stick input, E-Stop, stale data and USB loss cancel them. Manual drive and manual gripper work without the vision computer.
3. A vision request can only start a block pickup. It cannot release anything, cannot bypass inventory interlocks and cannot start Mustika handover.
4. Log-only trials precede actuation; wheels-up actuation precedes combined alignment trials. The false-trigger limit is agreed before the trials (TBD).

**Open decisions:** operator hold-to-permit versus fully automatic trigger; vision computer (laptop, later mini PC, or a Raspberry Pi); gripper actuator type.

**Plans:** TBD

### Phase 4: Assisted driving and localization

**Goal:** Give the operator predictable field-centric assistance and provide navigation with a qualified onboard pose.

**Mode:** mvp

**Depends on:** Phases 1 and 2.

**Requirements:** DRV-02, DRV-03, DRV-04, ODOM-01, ODOM-02, ODOM-03

**Success Criteria** (what must be TRUE):

1. Heading hold, snap targets, measured-angle reversal, cosine scaling and low-speed heading retention produce continuous bounded outputs across angle wrap and reversal thresholds. Star-lock has a distinct neutral state and its physical holding ability is measured during ramp acceptance.
2. Diagonal acceleration respects the same translation limit as a cardinal command. Loaded operation uses its configured envelope, and chassis integration error improves under combined translation and rotation.
3. Replay verifies SE(2) odometry, timestamp handling, slip residuals, loss and return of module feedback, uncertainty reporting and invalid-heading fallback. Core drive and pose estimation operate with optional range sensors absent.

**Plans:** TBD

### Phase 5: Onboard field navigation

**Goal:** Execute host-free semi-auto routes and keep the moving robot and cargo within field limits.

**Mode:** mvp

**Depends on:** Phases 2 and 4.

**Requirements:** NAV-01, NAV-02, NAV-03, NAV-04, NAV-05, NAV-06

**Success Criteria** (what must be TRUE):

1. Simulation exercises mirrored paths, pose-qualified Retry and handover, and footprint constraints on both sides, including rotation, gripper extension, load and stale pose.
2. The operator can execute a profiled onboard path without ROS. The tracker transitions to terminal pose control and cancels promptly on manual input, Retry or invalid pose.
3. The ramp remains straight and heading-locked through smoothing and tracking. Projection and gravity-compensation tests cover entry, ascent, descent and exit for both sides, with clearance and holding verified on hardware during acceptance.
4. A gamepad-triggered macro sequences travel and gripper requests and reports its outcome. Cancellation prevents queued steps from running, and Mustika release still requires the separate handover chord.

**Plans:** TBD

### Phase 6: Detachable ROS 2

**Goal:** Observe and record the robot under Humble and issue authorized host requests without compromising standalone control.

**Mode:** mvp

**Depends on:** Phases 2–5.

**Requirements:** ROS-01, ROS-02, ROS-03

**Success Criteria** (what must be TRUE):

1. The Humble Distrobox builds and starts the micro-ROS agent with serial access, displays the robot in RViz2 and records and replays status, odometry, IMU and gripper events.
2. Launch tests prove a single odometry publisher in each profile, correct transforms and QoS, and exclusive local EKF ownership of odom → base_footprint when the EKF is enabled.
3. USB removal during gamepad control, host motion and a host gripper request yields the specified local behavior. Reconnection leaves manual timing within budget and old host requests remain expired.

**Plans:** TBD

### Phase 7: Pit tooling and match acceptance

**Goal:** Give maintainers offline tuning and analysis tools and collect the evidence needed for match use.

**Mode:** mvp

**Depends on:** Phases 1–6.

**Requirements:** PLAT-03, RULE-01, TOOL-01, TOOL-02, TOOL-03, TOOL-04, TOOL-05, VER-01

**Success Criteria** (what must be TRUE):

1. Offline Web Serial tools run an armed tuning session, capture step response and gripper events, exit safely on disconnect, and export valid gains and actuation timings. Calibrated absolute zeros and effective wheel diameters round-trip through the firmware configuration generator.
2. The field visualization loads the deployed field schema, replays the mirrored ramp routes and displays controller behavior. Equivalent diagnostics render from SD and rosbag2 fixtures.
3. PlatformIO and Humble verification records include flash/RAM and control timing under saturated transport, logging and reconnect. Software evidence is complete before operator-run bench and floor tests.
4. Physical acceptance covers both field sides, loaded ramp clearance and retention, direct handover, Retry, manual override, E-Stop and a laptop-detached run without TR–BR signalling.

**Plans:** TBD

## Progress

| Phase | Plans Complete | Status | Completed |
|---|---|---|---|
| 1. Standalone manual drive | 1/4 | Ready to plan | — |
| 2. Carry and operator control | 0/TBD | Pending | — |
| 3. Vision-assisted pickup | 0/TBD | Pending | — |
| 4. Assisted driving and localization | 0/TBD | Pending | — |
| 5. Onboard field navigation | 0/TBD | Pending | — |
| 6. Detachable ROS 2 | 0/TBD | Pending | — |
| 7. Pit tooling and match acceptance | 0/TBD | Pending | — |
