# Verification And Evidence

**Status:** host evidence recorded for the Phase 1 wire contract. No physical test
has been performed.
**Requirements:** INT-01 … INT-04, SAF-06, SAF-08.

## 1. Claim Levels

Every item is recorded at one of these levels:

| Level | Meaning | Allowed claim |
|-------|---------|---------------|
| Specification | Written contract only | "Specified" |
| Implemented | Source exists | "Implemented" |
| Software verified | Build/test passed | "Software verified" |
| Physically verified | Bench/floor/field test passed | "Verified" |
| Blocked | Missing source, environment, or hardware evidence | "Blocked" |

A unit test cannot close a physical acceptance criterion. A missing board is
`BLOCKED`, not `PASS`.

No row may be promoted above `Software verified` without a filled template from
`docs/evidence/`. A passing build is never a physical claim: bench and floor rows
stay `BLOCKED` until the filled record exists.

## 2. Evidence Record

Each record contains:

```text
ID / requirement
source commit or working tree state
host/container and tool versions
command + working directory + exit code
artifact path and checksum where applicable
operator and physical fixture
result: PASS / FAIL / BLOCKED / N/A with reason
```

## 3. Software Gates

| Gate | Command | Current result |
|------|---------|----------------|
| Native domain build | `cmake --build build/native --parallel` | PASS |
| Native tests | `ctest --test-dir build/native --output-on-failure` | PASS, 23/23 |
| Wire contract | `tr_protocol_test`, `tr_messages_test`, `tr_stream_parser_test` | PASS |
| Golden vectors | `tr_golden_vectors_test`, `tr_golden_vectors_in_sync` | PASS |
| Command gate | `tr_command_gate_test` | PASS |
| Bench endpoints | `tr_bench_link_test`, `tr_bench_sim_test`, `tr_pty_loopback_test` | PASS |
| Fault suite | `tr_fault_drop`, `tr_fault_crc_flip`, `tr_fault_truncate`, `tr_fault_split`, `tr_fault_duplicate`, `tr_fault_reorder`, `tr_fault_ttl_delay`, `tr_fault_noise_burst`, `tr_fault_baud_mismatch`, `tr_fault_oversize` | PASS |
| Parameter layer | `tr_parameter_store_test`, `tr_parameter_config_check` | PASS |
| Domain include boundary | `grep -rnE 'include <(Arduino|stm32f1xx_hal|stm32f4xx_hal|rclcpp|rcl/|micro_ros)' shared/` | PASS, no match |
| Config production rejection | `python3 tools/scripts/generate_config.py --check` | PASS, exits 1 with unresolved critical fields |
| Config generation determinism | two `--allow-bench-tbd` runs, `cmp` both outputs | PASS, byte-identical |
| Config generator tests | `python3 -m unittest tools/scripts/test_generate_config.py` | PASS, 2/2 |
| Pin register | `python3 tools/scripts/check_pin_register.py` | PASS, 0 errors |
| No TR-BR path | `python3 tools/scripts/check_no_tr_br.py` | PASS, no primitive in scanned source |
| Docs consistency | `python3 tools/scripts/check_docs_consistency.py` | PASS, 0 errors |
| Traceability | `python3 tools/scripts/check_traceability.py` | PASS, 70/70 mapped |
| Firmware bench compile | `pio run -d master -e teensy41_bench`, `pio run -d slave -e bluepill_f103c8_bench` | PASS both, `TR bench build` present |
| Firmware production build | `pio run -d master -e teensy41`, `pio run -d slave -e bluepill_f103c8` | BLOCKED by design, `TR-CONFIG-GUARD: refusing production build` while TBD remain |
| ROS 2 build | `colcon build --base-paths ros2_ws ...` | BLOCKED: `AMENT_PREFIX_PATH` unset on the host, ROS 2 Humble environment not sourced |

No row claims more than software. The production firmware artifact stays
`BLOCKED` while `TBD` values remain; the ROS 2 gate is `BLOCKED` on this host and
is only runnable inside the Humble Distrobox.

## 4. Fault Matrix

| Fault | Injection | Expected | Status |
|-------|-----------|----------|--------|
| CRC error | Flip payload/header bit | Reject frame, no state change, no reply | PASS (`tr_fault_crc_flip`, `tr_stream_parser_test`) |
| Truncated frame | Short buffer | Bounded wait, resync | PASS (`tr_fault_truncate`) |
| Wrong version/type | Mutate header | Reject with Nack after a valid CRC | PASS (`tr_fault_oversize`, `tr_stream_parser_test`) |
| Duplicate sequence | Replay frame | One `Nack(kSequence)`, no actuation | PASS (`tr_fault_duplicate`, `tr_fault_reorder`) |
| Master UART loss | Disconnect cable | Slave zero drive, hold steering | PASS in simulation (`tr_command_gate_test`); physical BLOCKED |
| Slave UART loss | Disconnect cable | Master marks stale, safe response | BLOCKED |
| Module reboot | Reset board | Re-home or fault per mode | BLOCKED |
| IMU stale | Stop I2C updates | Hold heading or degrade | BLOCKED |
| IMU jump | Inject bad orientation | Reject/limit, report | BLOCKED |
| E-Stop during motion | Physical switch | Latched stop, re-arm required | BLOCKED |
| USB host loss | Unplug joystick | Stop drive, hold steering | BLOCKED |
| ROS loss | Stop agent | Manual unaffected | BLOCKED |
| Fence approach | Simulated pose | Clip inward component | BLOCKED |
| Gripper power loss | Remove actuator power | Defined retention behavior | BLOCKED on OD-04 |
| Tick overflow | Synthetic counter wrap | Continuous odometry | BLOCKED |

## 5. Physical Gates

### Bench, Wheels Lifted

1. Power and E-Stop check.
2. Board identity and firmware version.
3. UART loopback and CRC counters.
4. One module angle/speed response.
5. Three-module response.
6. Joystick override.
7. Watchdog and reconnect.
8. Gripper valve timing without load.

### Floor

1. Low-speed straight and rotate.
2. Odometry push/rotate calibration.
3. Emergency stop distance.
4. Ramp approach and traversal.
5. Fence approach.
6. Gripper pick/carry/release in a controlled zone.
7. Handover rehearsal with a soft/representative object.
8. Retry during motion.

### Match Readiness

1. 180-second endurance without laptop.
2. Full fault matrix with recorded outcomes.
3. All `OD-*` decisions closed or explicitly blocking.
4. Rule compliance review.
5. Operator checklist signed off.

## 6. Initial Evidence Log

| Date | Gate | Command | Result | Notes |
|------|------|---------|--------|-------|
| 2026-11-22 | Native configure | `cmake -S . -B build/native -DTR_BUILD_TESTS=ON` | PASS | GCC 16.2.1 |
| 2026-11-22 | Native build | `cmake --build build/native --parallel` | PASS | Initial interface-only manifest failed; fixed |
| 2026-11-22 | Native tests | `ctest --test-dir build/native --output-on-failure` | PASS | 2/2; timestamp layout bug found and fixed |
| 2026-11-22 | Config guard | `python3 tools/scripts/generate_config.py --check` | PASS | Correctly refuses unresolved critical fields |
| 2026-11-22 | Config tests | `python3 -m unittest tools/scripts/test_generate_config.py` | PASS | 2/2 |
| 2026-11-22 | Firmware build | `pio run` | BLOCKED | No firmware source/manifests yet |
| 2026-11-22 | ROS 2 build | `colcon build` | BLOCKED | No packages yet |
| 2026-11-22 | Physical | — | BLOCKED | Hardware not operated |
| 2026-11-28 | Native configure | `cmake -S . -B build/native -DTR_BUILD_TESTS=ON` | PASS | CMake 4.4.5, GCC 16.2.1, cwd repo root |
| 2026-11-28 | Native build + tests | `cmake --build build/native --parallel && ctest --test-dir build/native --output-on-failure` | PASS | 2/2 |
| 2026-11-28 | Domain include boundary | `grep -rnE '^#include ...(Arduino|stm32f1xx_hal|stm32f4xx_hal|rclcpp|rcl/|micro_ros)' shared/` | PASS | No match, exit 1 from grep |
| 2026-11-28 | Config production rejection | `python3 tools/scripts/generate_config.py --check` | PASS | Exit 1, `Unresolved critical fields` present; no hard-coded count |
| 2026-11-28 | Config determinism | two `--allow-bench-tbd` generations, `cmp` | PASS | Exit 0, byte-identical `tr_config.h` and `robot.ros.yaml` |
| 2026-11-28 | Config tests | `python3 -m unittest tools/scripts/test_generate_config.py` | PASS | 2/2 |
| 2026-11-28 | Pin register | `python3 tools/scripts/check_pin_register.py` | PASS | 46 pin paths, 24 register rows, 7 source files, 0 errors |
| 2026-11-28 | No TR-BR path | `python3 tools/scripts/check_no_tr_br.py` | PASS | 24 files scanned, no primitive |
| 2026-11-28 | Docs consistency + traceability | `check_docs_consistency.py`, `check_traceability.py` | PASS | 0 errors, 70/70 mapped |
| 2026-11-28 | Master bench compile | `pio run -d master -e teensy41_bench` | PASS | PlatformIO 6.2.0, `teensy@6.0.0`, `TR bench build` in log |
| 2026-11-28 | Slave bench compile | `pio run -d slave -e bluepill_f103c8_bench` | PASS | `ststm32@20.0.0`, `TR bench build` in log |
| 2026-11-28 | Master production refusal | `pio run -d master -e teensy41` | BLOCKED by design | Exit 1, `TR-CONFIG-GUARD: refusing production build` |
| 2026-11-28 | Slave production refusal | `pio run -d slave -e bluepill_f103c8` | BLOCKED by design | Exit 1, `TR-CONFIG-GUARD: refusing production build` |
| 2026-11-28 | ROS 2 workspace build | `colcon build --base-paths ros2_ws ...` | BLOCKED | `AMENT_PREFIX_PATH` unset, `ros2` absent on host; run inside Humble Distrobox |
| 2026-11-28 | Wire contract / parser / gate / bench | `ctest --test-dir build/native --output-on-failure` | PASS | 23/23, CMake 4.4.5, GCC 16.2.1 |
| 2026-11-28 | Golden vector drift | `tr_golden_vectors_in_sync` | PASS | Header regenerates byte-identically |
| 2026-11-28 | Fault suite | ten `tr_fault_*` targets | PASS | Each case registered separately |
| 2026-11-28 | Script and docs checks | `python3 -m unittest discover -s tools/scripts`, `check_docs_terms.py` | PASS | 22 tests, 0 doc term errors |
| 2026-11-28 | Physical | — | BLOCKED | Hardware not operated |

## 7. Templates

- `docs/evidence/PIN_VERIFICATION_TEMPLATE.md`
- `docs/evidence/BENCH_TEST_TEMPLATE.md`
- `docs/evidence/FIELD_TEST_TEMPLATE.md`
