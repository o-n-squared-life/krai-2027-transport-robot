# Configuration

**Status:** specification plus a working validation/generation script.
**Requirements:** FND-02, FND-03, TUL-02.

## 1. Canonical Source

`config/robot.yaml` is the only hand-edited configuration source for values
shared by firmware, ROS 2, and tooling. Generated files live in
`config/generated/` and are ignored by Git.

```text
robot.yaml
   ├── validate
   ├── generate -> tr_config.h
   └── generate -> robot.ros.yaml
```

## 2. Profiles

| Profile | Purpose | TBD allowed |
|---------|---------|-------------|
| `production` | Robot build and match use | No |
| `bench_only` | Bench fixture with explicitly named placeholders | Yes, with warning |
| `simulation` | Host tests with deterministic fixture | Yes, isolated |

The profile is a required field. A bench profile must never be flashed as the
production profile without an explicit review.

## 3. Units

| Quantity | Unit | Example key |
|----------|------|-------------|
| Length | m (ROS/domain), mm (field) | `position_x_m`, `length_mm` |
| Angle | rad | `steer_zero_rad` |
| Angular velocity | rad/s | `max_angular_rps` |
| Linear velocity | m/s | `max_linear_mps` |
| Acceleration | m/s² | `max_linear_accel_mps2` |
| Time | ms or s in the key | `timeout_ms` |
| Encoder | ticks/rev | `drive_encoder_ticks_per_rev` |

No key without a unit may represent a physical quantity.

## 4. Validation

```bash
python3 tools/scripts/generate_config.py --check
python3 tools/scripts/generate_config.py --check --allow-bench-tbd
python3 -m unittest tools/scripts/test_generate_config.py
```

Production validation fails when any of these is unresolved:

- E-Stop pin or polarity,
- gripper power-loss retention,
- IMU mounting yaw,
- module geometry, zero, directions, ticks, wheel diameter,
- control gains and limits,
- valve pins or action profiles.

## 5. Promotion Of A Calibrated Value

1. Run the calibration procedure with a named fixture.
2. Save raw data under `artifacts/` with date/operator.
3. Update `config/robot.yaml` only after review.
4. Regenerate outputs.
5. Run native tests and the relevant bench test.
6. Record evidence in `docs/VERIFICATION.md`.

## 6. Prohibited Patterns

- A `TBD` fallback hidden in C++ (`#define PIN 0`).
- Duplicate constants in master and slave.
- Hand-editing `config/generated/`.
- Using a measured value from another robot without a calibration record.
- A tool writing directly to firmware source.

## 7. Open Configuration Decisions

- Parameter persistence: RAM-only for tuning sessions or versioned flash slots.
- Whether slave-local gains are generated per module or selected by module ID at
  runtime.
- Canonical source format for path files and mission scripts.
