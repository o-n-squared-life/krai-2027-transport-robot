# Walking Skeleton — ABU Robocon 2027 Transporter Robot

**Phase:** 1  
**Generated:** 2026-11-27

## Capability to prove

One synthetic forward gamepad report produces positive signed wheel commands through the production authority, kinematics, encoded UART and module application path. The module can report its measured state back through the same path. Native tests replace peripheral I/O with deterministic fakes and embedded builds keep outputs inhibited until configuration is qualified.

## Architectural decisions

| Boundary | Choice | Rationale |
|---|---|---|
| Build | One PlatformIO manifest with Teensy 4.1, STM32F103C8 and native environments | The same bounded C++ code runs on both targets and in verification. |
| Authority | Teensy arbiter, STM32 independent local timeout and hardwired power isolation | Loss of the host, a controller session, or module feedback cannot authorize motion. |
| Data | Fixed-capacity protocol with explicit byte serialization and typed configuration compiled from YAML | Wire compatibility and machine inputs are checked independently of C++ structure layout. |
| Layout | Board adapters in firmware, portable control and codec in libraries, test-only clock/transport fixtures in tests | Native substitutes peripherals while exercising actual control behavior. |
| Exercise | Run the native PlatformIO suite from repo root | No physical device is needed to verify the tracer. Test the integrated chassis on separately authorized hardware. |

## Planned slices

1. Prove a native gamepad-to-module trace and establish board build environments.
2. Enforce validated maps, round-trip motion math, bounded UART and explicit re-enable on link failure.
3. Feed qualified steering and drive sensor samples into closed loops and check fallback and fault behavior.
4. Bind the tested application to board adapters, verify all three links and local operator authority, and collect software gate evidence.

## Source coverage

| Source | Criteria | Plans |
|---|---|---|
| Roadmap | Laptop-free gamepad path on the three-module target. | 01-01 and 01-04 |
| Requirements | PLAT-01 and PLAT-02. | 01-01 and 01-02 |
| Requirements | LINK-01, LINK-02, LINK-03. | 01-01, 01-02 and 01-04 |
| Requirements | MOD-01, MOD-02, MOD-03. | 01-03 |
| Requirements | SAFE-01 and DRV-01. | 01-01, 01-02 and 01-04 |
| Context | D-01 inventorial unknowns and D-02 native fixtures/inhibited targets. | 01-01, 01-02 and 01-04 |
| Context | D-03 builds and operator evidence and D-04 authority recovery. | 01-02 and 01-04 |
| Context | D-05 hybrid, validated fallback and loss response. | 01-03 |
| Research | Toolchain/cache, fixed endpoints, owner boundaries, verified mappings, timing and staged evidence. | 01-01 through 01-04 |
| Research | USB report freshness, separate liveness clocks, and STM32 timer mode/rollover. | 01-02 through 01-04 |

Carry control begins in Phase 2. Field-centric assistance and odometry begin in Phase 4, followed by on-robot route tracking, detachable ROS 2 and the pit workflows.
