# Development And Build

**Status:** specification. Tool availability was checked, but no firmware build
or ROS 2 build has been completed for this repository.

## 1. Environment

Target host:

- Arch Linux,
- Distrobox Ubuntu 22.04,
- ROS 2 Humble,
- PlatformIO available on the host,
- user in `uucp` for serial access.

The repository must not depend on laptop-only absolute paths in production
packages. Scripts resolve paths from the repository root.

## 2. Native Domain Build

```bash
cmake -S . -B build/native -DTR_BUILD_TESTS=ON
cmake --build build/native --parallel
ctest --test-dir build/native --output-on-failure
```

This is the fastest gate and must not require board SDKs.

## 3. Configuration Gate

```bash
python3 tools/scripts/generate_config.py --check
python3 -m unittest tools/scripts/test_generate_config.py
```

`--check` must fail while production-critical values are `TBD`. That is expected
until hardware measurement is complete.

## 4. Firmware Build

```bash
python3 tools/scripts/generate_config.py --allow-bench-tbd
pio run -d master -e teensy41_bench
pio run -d slave -e bluepill_f103c8_bench
pio run -d master -e teensy41
pio run -d slave -e bluepill_f103c8
```

`teensy41_bench` and `bluepill_f103c8_bench` are the only environments that
compile while configuration is unresolved. They define `-DTR_BENCH_ALLOW_TBD=1`,
print `TR bench build`, and are never flashed by tooling.

`teensy41` and `bluepill_f103c8` are the production environments. Both are
**expected to exit non-zero** with `TR-CONFIG-GUARD: refusing production build`
until every critical `TBD` in `config/robot.yaml` is resolved. A production build
that succeeds while `generate_config.py --check` fails is a defect.

No manifest declares an upload port or a programming target, and no verification
step programs a board.

## 5. ROS 2 Build

Inside the Humble Distrobox after sourcing `/opt/ros/humble/setup.bash`, from the
repository root:

```bash
colcon build --base-paths ros2_ws --build-base ros2_ws/build --install-base ros2_ws/install --log-base ros2_ws/log
colcon test --base-paths ros2_ws --build-base ros2_ws/build --install-base ros2_ws/install --log-base ros2_ws/log
colcon test-result --verbose --test-result-base ros2_ws/build
```

The workspace holds one package, `tr_foundation`, that declares no nodes and no
interfaces. A host without `colcon` or without `AMENT_PREFIX_PATH` reports
`BLOCKED`, never `PASS`.

## 6. Static Checks

Checks that exist today:

- configuration gate: `python3 tools/scripts/generate_config.py --check`,
- pin register: `python3 tools/scripts/check_pin_register.py`,
- no TR-BR path: `python3 tools/scripts/check_no_tr_br.py`,
- docs consistency: `python3 tools/scripts/check_docs_consistency.py`,
- traceability: `python3 tools/scripts/check_traceability.py`.

The include boundary is enforced structurally, not by a lint pass: `shared/` is
compiled by the host toolchain with no vendor include path, so a board or ROS
header in the domain is a build break. The explicit regression check is:

```bash
! grep -rnE '#[[:space:]]*include[[:space:]]*[<"](Arduino|stm32f1xx_hal|stm32f4xx_hal|rclcpp|rcl/|micro_ros)' shared/
```

Planned, not yet implemented: forbidden-API scan for `delay(`, `String`, `new`,
`malloc`, `delete`, and `std::vector` in control paths; `static_assert` layout
locks; TF ownership check; generated-file freshness check.

## 7. Test Layout

| Layer | Location | May use hardware? |
|-------|----------|-------------------|
| Domain | `shared/tests/` | No |
| Protocol | `shared/tests/` | No |
| Bench simulator | `bench/test/` | No |
| Master integration | `master/test/` | Mocked or bench |
| Slave integration | `slave/test/` | Mocked or bench |
| ROS 2 | `ros2_ws/src/*/test/` | No hardware required |

## 8. Upload And Flash Policy

No automatic upload. A flash request requires:

1. explicit action authorization,
2. board/module identity,
3. known pin mapping or an explicitly labeled bench profile,
4. wheels lifted for first motion,
5. physical E-Stop within reach,
6. operator present.

Build permission is not flash permission.

## 9. Logging

Preferred artifacts:

- native test output,
- protocol golden vectors,
- serial capture with timestamps,
- SD CSV log,
- rosbag2,
- calibration raw data.

Each artifact records source commit, build profile, board identity, and operator.
Do not commit large bags or raw logs; store them under `artifacts/` with a
manifest entry.

## 10. Tooling

- Web Serial tool must be a single offline HTML file.
- It must use the framed binary protocol, not a private text dialect.
- It must include STOP/Esc, a simulator mode, and export to canonical YAML.
- Prefer no build step and no external CDN.
