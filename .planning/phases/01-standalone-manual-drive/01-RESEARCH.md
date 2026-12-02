# Phase 1: Standalone manual drive — Research

**Researched:** 2026-11-27  
**Confidence:** High for local tool metadata and project scope. Hardware readiness and timing remain unverified.

<user_constraints>
## User Constraints

The following decisions are carried forward verbatim from [Phase 1 context](01-CONTEXT.md#implementation-decisions), lines 16–31 and 80–82.

### Bench hardware

- **D-01** — Plan against the specified target boards. The gamepad model and USB Host connection, available board and complete-module counts, installed steering and drive sensors, actual pin/timer assignments, measured geometry and encoder scales, motor-driver safe-output behavior, and E-Stop wiring status are TBD. The user asked to continue before supplying the bench inventory.
- **D-02** — Use fixtures for native tests and all three simulated serial links. Keep physical outputs inhibited for any required configuration still marked TBD. Plan for a single secured module to verify its local feedback and outputs when one is available. Full Phase 1 physical acceptance requires all three installed modules, the verified gamepad, and real hardwired E-Stop evidence. A single-module result counts as commissioning evidence only.
- **D-03** — Run affected PlatformIO builds and native tests in the repository before any operator-run bench procedure. Record build commands, exit status, flash and RAM use. Physical checks require wheels clear of the floor and the hardwired E-Stop within reach. Any flashing requires explicit authorization and confirmed board/module identity.

### Existing safety decisions

- **D-04** — Keep actuator power isolation independent of firmware. Re-arm after E-Stop requires E-Stop released, neutral sticks, cleared faults and deliberate operator input. A stale, rebooted or unhomed module inhibits chassis motion until qualified feedback and explicit enable sequencing are restored.
- **D-05** — Hybrid steering seeds from a calibrated AS5600 and uses quadrature for the fast loop. Validate AS5600-only operation within reduced limits before enabling that profile. Loss of all valid steering feedback inhibits motion. Missing drive encoder feedback inhibits active drive.

### Planning defaults for choices left open

- Use deliberate arming after boot or loss of motion authority as the working default. Validate the exact operator gesture against the gamepad once selected. Reconnection alone cannot restore motion.
- Treat AS5600-only as a provisioned, validated startup profile. Plan for a stop and deliberate recovery on loss of the active steering source. Automatic in-motion switching remains an open behavior choice.
- Carry forward the proposed COBS, CRC-16, shared SI schema and 120 ms watchdog. Leave exact serialization, frame budgets, timeout tolerances and peripheral choices to research and planning within the approved bounds.
## Later Phases

Gripper and Retry are Phase 2. Field-centric assists and odometry are Phase 3. Ramp tracking and field fences are Phase 4. ROS 2 integration is Phase 5. Web Serial tuning, logging and final match acceptance are Phase 6.

</user_constraints>

## Summary

Start with a native trajectory from an injected gamepad sample through command authority, three in-memory UART endpoints, the module application, and observable fake actuator outputs. Compile the same production control and protocol libraries into both boards through a single root PlatformIO graph. Expand to fault injection and board drivers with real outputs inhibited for unresolved configurations. [VERIFIED: .planning/PROJECT.md:59-67] The project calls for a “Root PlatformIO manifest with separate Teensy, STM32 and native environments” and “Versioned YAML with deterministic generation for firmware.” This is a proposed implementation order based on that scope.

Use a bounded hardware inventory and confirmation artifact to separate board builds from pinout, motor-driver safe-state, and wheels-up evidence. The tests and adapter compile can proceed while these physical facts are TBD. [VERIFIED: .planning/phases/01-standalone-manual-drive/01-CONTEXT.md:16-25] “A single-module result counts as commissioning evidence only.”

## Architectural Responsibility Map

| Capability | Primary owner | Boundary |
|---|---|---|
| Gamepad device and hardwired E-Stop status | Teensy hardware adapter | Feed device identity plus valid, fresh reports and raw status into the authority logic. |
| Motion authority and swerve kinematics | Portable master application, scheduled by Teensy | Gate on neutral/fresh input, explicit enable, E-Stop status, configuration and all three healthy modules. |
| UART framing, validation and session decisions | Shared codec and endpoint state | Board I/O handles bytes with fixed-capacity RX/TX; explicit wire layout is independent of native ABI. |
| Closed-loop control and actuator inhibit | Portable module application, driven by STM32 hardware adapter | Use timestamped encoder measurements and per-output limits; local watchdog remains active independently of the Teensy. |
| Physical acceptability | Operator and hardware evidence | Identify each board and verify hardwired power isolation, safe output behavior and calibration before energizing hardware. |

The ownership table is a recommendation grounded in the phase description and project architecture.

<phase_requirements>
## Phase Requirements

| IDs | Implementation and evidence |
|---|---|
| PLAT-01, PLAT-02 | Root environments, board compile and memory report; deterministic config validation and authorization tied to qualified configuration. |
| LINK-01, LINK-02, LINK-03 | Shared codec and endpoint policy, golden vectors, three independent fake transports and timing/fault injection. |
| MOD-01, MOD-02, MOD-03 | Qualified sensor profiles and wrap-safe encoder input, bounded loops, angle/velocity response and feedback-loss fixtures. |
| SAFE-01, DRV-01 | Host-free gamepad-to-module slice, native transition checks and operator-run acceptance. |

</phase_requirements>

## Project Constraints (from AGENTS.md)

- Apply the project skill routing for embedded real-time C++, PlatformIO builds, REP-103/protocol, and robotics testing during execution. Preserve the source backlog order and map T0.1–T0.4, T1.1–T1.4 and the applicable T2.3 portion to plans using Phase 1 context. The greenfield wire and closed-loop requirements supersede historical compatibility instructions. [VERIFIED: AGENTS.md:11-34; .planning/PROJECT.md:61-67]
- Keep controller code linkable natively, bounded, and free of delay(), Arduino String and heap allocation/deallocation in real-time paths. Keep pin assignments centralized. Use measured geometry and configured signs. Maintain the target module UART order in the mapping reference while checking installed wiring. [VERIFIED: AGENTS.md:49-58] The target is “Modul 1 pada `Serial5`, Modul 2 pada `Serial4`, dan Modul 3 pada `Serial3`”. [VERIFIED: .planning/PROJECT.md:48-55]
- Show the proposed patch and a brief plan before editing kinematics, the shared protocol header or the STM32 main entry point. Keep one owner per file. Review logic, timing, faults, protocol and tests independently where possible. [VERIFIED: AGENTS.md:74-83]
- Keep USB Device serial reserved and the Phase 1 runtime independently bootable. Preserve physical E-Stop power isolation and status-only firmware handling. Pass build and native test gates before giving physical bench steps. Keep hardware programming outside execution unless explicitly authorized with identified hardware, wheels off the floor and E-Stop in reach. [VERIFIED: AGENTS.md:42-66,74-83]

## Standard Stack and Environment Availability

The paths below are observations of installed manifests under the PlatformIO core at `/home/zuckdorsey/.platformio`. Compatible project builds will be established in execution.

| Tool or platform | Local evidence | Plan consequence |
|---|---|---|
| PlatformIO Core | `pio --version` printed `PlatformIO Core, version 6.2.0`. [VERIFIED: command output] | Pin and record resolved tool packages. |
| Native PlatformIO platform | `"version": "1.2.1"`. [VERIFIED: installed platforms/native/platform.json:15-19] | Host GCC reported 16.2.1. Exercise the same pure C++ core from a native environment. |
| Teensy | Platform `"version": "6.0.0"` and Arduino constraint `"version": "~1.162.0"`. [VERIFIED: installed platforms/teensy/platform.json:22-27,53-58] | Installed Arduino package is 1.162.0 and Teensy ARM toolchain package is 1.150201.0. Candidate pinned set for build preflight. [VERIFIED: installed package.json metadata] |
| STM32 | Platform `"version": "20.0.0"` and Arduino constraint `"version": "~4.30000.0"`. [VERIFIED: installed platforms/ststm32/platform.json:21,195-200] | Board manifest declares `"mcu": "stm32f103c8t6"`, `"maximum_ram_size": 20480` and `"maximum_size": 65536`. [VERIFIED: installed platforms/ststm32/boards/bluepill_f103c8.json:20,48-49] |
| YAML tooling | `python3 --version` printed `Python 3.14.9`; `import yaml` reported `6.0.3` in the current shell. [VERIFIED: command output] | Use the available host YAML parser in the generator. Record its version and keep it outside embedded builds. |


A `pio test --help` probe printed usage and reported `HomeDirPermissionsError` during telemetry finalization at `/home/zuckdorsey/.platformio/.cache`. Establish an isolated writable PlatformIO core/cache as needed. Check whether installed packages can be reused there before relying on package downloads. If package resolution fails, record the failure and preserve the separate build gate. External documentation lookup failed with `curl: (6) Could not resolve host: docs.platformio.org`. The sources available here are the project and installed package headers/manifests. [VERIFIED: command output]

## Architecture Patterns

```text
USB Host gamepad + physical E-Stop status
  → Teensy adapter → authority gate → REP-103 kinematics → bounded UART × 3
                        ↑                               ↕ measured status
              explicit enable + valid modules       STM32 codec/session/watchdog
                                                         → steer/drive controller
                                                         → output inhibit + HAL
```

- Use normal Teensy USB Host service and event APIs. The installed USBHost_t36 source exposes `static void Task();` and `bool    available() { return joystickEvent; }`. The Xbox report branch includes `if (anychange) joystickEvent = true;`. A gamepad freshness rule based only on change notifications would reject steady inputs on this path. Demonstrate repeated identical reports and actual input loss on the selected controller; keep unknown profiles inhibited. [VERIFIED: installed USBHost_t36/USBHost_t36.h:278,994-1024; USBHost_t36/joystick.cpp:1188-1207]
- Prefer the installed STM32 timer encoder peripheral through the actual remap/timer ownership layer. The STM32F1 HAL declares `TIM_ENCODERMODE_TI12` with comment “Quadrature encoder mode 3, x4 mode, counts up/down on both TI1FP1 and TI2FP2 edges depending on the level of the other input.” Verify two channels on the same free timer, distinct from PWM ownership, and exercise signed deltas and aliasing limits around wrap. [VERIFIED: installed STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h:664,1995-2004]
- Proposed codec shape: COBS delimiter, compile-time maximum frame, explicit little-endian field serialization, bounded parser slices and CRC check before interpreting or committing state. Publish accepted command age separate from byte/packet activity. Fresh disable can lower authority and clear pending outputs; only a fresh qualified motion command may maintain running authority. Define boot identity behavior, sequence wrap, receive-age semantics, re-arm handshake, each step's scope and test vectors in the wire contract. [VERIFIED: .planning/PROJECT.md:59-67; .planning/REQUIREMENTS.md:14-16] The requirement states “Stale, replayed, wrong-session, out-of-range or corrupt frames never refresh the watchdog.”
- Proposed module scheduling: discrete due times from a monotonic tick; implement steering as wrap-aware position PID with feedforward, saturation and anti-windup, and signed m/s as kS/kV/kA plus PI. Ensure reset/inhibit discards stale controller state and suppresses integrator wind-up. Hold one coherent sensor snapshot per control step. [VERIFIED: .planning/PROJECT.md:50-55; .planning/REQUIREMENTS.md:17-19]
- Treat AS5600 sampling and recovery as bounded driver work. Exercise validity, offset and age independently of the inner loop. Assess worst-case I2C timeout before enabling the AS5600-only configuration; board measurements govern the reduced limits. [VERIFIED: .planning/phases/01-standalone-manual-drive/01-CONTEXT.md:24-31]

## Don’t Hand-Roll

Use board-provided USB Host enumeration/report decoding and STM32 HAL timer encoder functionality. Use the existing host YAML parser. Implement the fixed-size packet schema where the project requires a shared explicit layout, with independent golden vectors for wire conformance. [VERIFIED: local framework headers above; .planning/PROJECT.md:61-64]

## Common Pitfalls

- **TBD interpreted as usable.** Keep fixture configurations native-only. A target report can pass with hardware inhibited and should say so. Include a positive test with a qualified synthetic configuration and a negative test demonstrating default-off behavior. [VERIFIED: .planning/phases/01-standalone-manual-drive/01-CONTEXT.md:18-20]
- **Local watchdog treated as chassis coordination.** The 120 ms candidate module deadline and the master's stale-feedback response have separate clocks, responsibilities and tests. Preserve current-session sequence filtering and require explicit re-enable after resets. [VERIFIED: .planning/PROJECT.md:61; .planning/REQUIREMENTS.md:14-16]
- **HID constant input mistaken for data loss.** Verify actual report/link freshness for both steady-stick and disconnect in the native adapter contract and commissioning gate. [VERIFIED: installed USBHost_t36 code cited above]
- **Simulation used to claim loaded response.** Fixture tests establish math, limits, state transitions and timing logic. Capture actuator duty, boot angle error and response on real hardware as separate evidence. [VERIFIED: docs/TEST_AND_CALIBRATION.md:44-74]

## Security Domain

Use bounded frame length, type and range checks; reject invalid data before access to state or outputs. Session and sequence checks defend against stale/replayed frames in the local motion contract. CRC is an integrity check for accidental corruption; this protocol provides no cryptographic peer authentication. Authority remains a local safety decision, with explicit arming and independent hardwired power cut. There is no web login, web session or deployment in Phase 1. [VERIFIED: .planning/REQUIREMENTS.md:14-21] Recommendations apply to input validation, authority and fault containment at the motion boundary.

## Validation Architecture

### Test Framework

Use one root PlatformIO manifest and deterministic native C++ tests. Prefer a PlatformIO-supported framework already present in the executor's package cache, and confirm an actual offline test run before assuming framework availability. Reserve an offline host compiler smoke path for diagnosis if dependency resolution fails. The required gate remains `pio test -e native`. [VERIFIED: .planning/PROJECT.md:55,63; installed pio test help]

| Requirements | Automated evidence | Physical evidence |
|---|---|---|
| PLAT-01, PLAT-02 | `pio run -e teensy_master -e stm32_module` for candidate environments, `pio test -e native` for configuration cases. Inspect size output against caps; test incomplete and invalid maps and a valid fixture. | Inventory, confirm timer/pin ownership, calibration and safe driver outputs. |
| LINK-01–03 | Native golden commands and telemetry, per-port faults, corrupted and truncated frames, replay, wrap, liveness expiry, reboot and explicit recovery. | Confirm physical UART routing and observe timeout with wheels lifted after software gates. |
| MOD-01–03 | Fake clock, steering and drive feedback fixtures for angle seed/correction, wrap, saturation, stale/failover, reversed speed, tick overflow and anti-windup. | Verify AS5600 calibration, quadrature scaling, motor direction and qualified loop timing. |
| SAFE-01, DRV-01 | Native closed-loop tracer with three fake devices, gamepad signs, E-Stop truth table, neutral/fresh re-arm sequencing, loss and reconnect, and kinematics error below 1e-4. | Operator verifies hardwired isolation and laptop-detached boot/drive on a three-module chassis. |

- Wave 0 must create the build manifest, target/native test framework, a fake monotonic clock, three independent mock serial endpoints, fake input/feedback/output and a synthetic geometry. No firmware build or test ran during this research. [VERIFIED: phase directory scaffold inspection and command scope]
- Run focused native tests as each behavior is introduced. At phase close run full native and both target builds with logs, flash and RAM before any operator procedure. [VERIFIED: .planning/PROJECT.md:55; AGENTS.md:74-83]

## Open Questions and Assumptions

- Device identity, USB Host adapter and input-report cadence require operator evidence. Use a profile declaration and explicit physical validation on the eventual hardware. [VERIFIED: .planning/phases/01-standalone-manual-drive/01-CONTEXT.md:18]
- Motor-driver coast/brake/disable semantics, measured dimensions, sensor offsets, installed encoder behavior, board inventory, and E-Stop indication/power isolation remain TBD. Keep the software gate independent of hardware availability. [VERIFIED: .planning/phases/01-standalone-manual-drive/01-CONTEXT.md:18-25]
- A writable cache and installed platform metadata are plausible starting conditions, with build compatibility, runner dependency resolution, and complete RAM/flash budgets still unmeasured. Gate these with observed results. [ASSUMED]

## Sources

- Project authority and scope: AGENTS.md, .planning/PROJECT.md, .planning/REQUIREMENTS.md, .planning/ROADMAP.md, the Phase 1 context and its listed project references.
- Local primary sources: PlatformIO package/board JSON and framework headers under /home/zuckdorsey/.platformio; PlatformIO, Python, GCC and PyYAML command output.

