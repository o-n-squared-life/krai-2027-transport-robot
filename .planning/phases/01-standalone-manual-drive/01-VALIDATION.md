---
phase: "01"
slug: standalone-manual-drive
status: draft
nyquist_compliant: false
wave_0_complete: false
created: "2026-11-27"
---

# Phase 1 Validation Strategy

## Test infrastructure

The first tracer creates the root PlatformIO manifest, native runner and fixtures. Use a fake monotonic clock and bounded in-memory UART streams. Use a writable PlatformIO core/cache if needed. Record exact package versions and environment failures as execution evidence.

| Gate | Command from the repository root | Failure signal |
|---|---|---|
| Native | `pio test -e native` | Nonzero exit or an expected test group absent from results. |
| Target builds | `pio run -e teensy_master -e stm32_module` | Nonzero exit, missing target output, or STM32 linked image over 65,536 bytes. Record RAM and flash for both targets. |

Run the native test gate after each logical task once the harness is created. Run both gates at each wave boundary and before software acceptance. Establish actual test duration on the first run.

## Per-task verification map

Each plan must name its automated commands and exact test cases. Replace the pending task labels with final plan/task identifiers when plans are written.

| Requirement | Expected evidence | Status |
|---|---|---|
| PLAT-01 | Both real target builds and native runner, STM32 flash/RAM accounting. | Pending |
| PLAT-02 | Reject conflicting peripheral assignments and unresolved required settings with hardware inhibit. | Pending |
| LINK-01 | Golden command and feedback vectors plus three addressed links through the production codec. | Pending |
| LINK-02 | Corrupt, oversize, truncated, wrong-session, stale and replayed input, sequence wrap and restart. | Pending |
| LINK-03 | Fake-clock watchdog boundary, safe sink, master stale feedback and re-enable tests. | Pending |
| MOD-01 | Calibrated absolute startup, bounded I2C failures, hybrid/fallback and invalid-angle stop. | Pending |
| MOD-02 | Wrap-aware control, saturation, recovery and bounded output. | Pending |
| MOD-03 | Signed speed, tick rollover, feedback loss and bounded feedforward/PI response. | Pending |
| SAFE-01 | Latch, neutral and deliberate re-arm tests, then physically verify independent power cut. | Pending |
| DRV-01 | REP-103 round trips and composed three-module native trace, then laptop-free wheels-up run. | Pending |

## Manual verification

Before the operator powers actuators, require passing software gates, identified hardware, confirmed E-Stop circuit, verified safe outputs, and wheels clear of the floor. A secured single module may supply commissioning evidence once available. Full physical acceptance needs verified gamepad input, three installed modules, measured geometry and real power-cut and re-arm evidence. All physical results are pending bench inventory. Any board programming requires explicit authorization.

## Sign-off

- [ ] Required test groups ran through PlatformIO and both targets built.
- [ ] Flash and RAM usage and software fault evidence recorded.
- [ ] Applicable operator-run physical evidence recorded separately.
