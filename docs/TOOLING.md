# Tooling

**Status:** specification. No tool is implemented.
**Requirements:** TUL-01 … TUL-05.

## 1. Principles

- Offline-first; no CDN or server dependency.
- Single-file HTML for pit use.
- One framed binary protocol shared with firmware.
- Explicit STOP/Esc and simulator mode.
- Export to canonical YAML, never directly to source.

## 2. Tool Modules

| Tool | Output | Safety |
|------|--------|--------|
| Module tuner | gains, limits, step response | Simulator first; hardware requires confirmation |
| Calibration wizard | zero, direction, ticks, diameter | Wheels lifted; raw data archived |
| Path designer | waypoints, constraints, smoothed profile | Field/footprint validation |
| Gripper tester | action timing and pressure | No load until retention is proven |
| Log analyzer | timing, residual, fault summary | Read-only |

## 3. Web Serial Flow

```text
connect -> identify endpoint -> read version -> select profile
        -> preview -> confirm -> apply -> read back -> export
```

Every write is acknowledged with the applied value. A mismatch is a failure.

## 4. Calibration

The wizard collects:

- module ID and board identity,
- encoder counts over a known number of turns,
- loaded wheel diameter from a push test,
- AS5600 raw value with the wheel at +x,
- direction observation,
- temperature/battery if available.

It rejects values outside physical limits and requires a repeat measurement where
the spread is too large.

## 5. Path Designer

The designer must show:

- Red/Blue mirror,
- Transfer Area,
- ramp,
- footprint at the current pose,
- fence margin,
- speed/curvature profile.

Export is a versioned path file with units and a checksum.

## 6. Log Analysis

Inputs: SD CSV and rosbag2.

Outputs:

- loop jitter,
- watchdog events,
- CRC/framing counters,
- odometry residual,
- fence events,
- gripper transitions,
- fault timeline.

## 7. Test Gates

- Parse a golden frame from firmware tests.
- Reject a corrupted frame without changing state.
- Simulator reproduces a recorded session.
- Export/import round-trip is byte-stable.
- No network access is required.
