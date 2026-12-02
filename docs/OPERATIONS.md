# Operations

**Status:** draft procedures. They are not yet validated on hardware.

## 1. Preconditions

No procedure below authorizes bypassing a physical E-Stop, lifting a robot without
a helper, or flashing a board without explicit permission.

## 2. Power-On

1. Confirm wheels are lifted or the robot is restrained.
2. Confirm E-Stop is reachable and physically tested.
3. Confirm battery voltage and fuse rating.
4. Power logic, observe boot/self-check.
5. Power actuators only after the E-Stop and safe state are confirmed.
6. Confirm firmware version, config profile, and module identities.

If any module is stale or the config is `bench_only`, do not proceed to floor
motion.

## 3. Bench Bring-Up

### Single Module

- Verify UART loopback and CRC counters.
- Verify encoder direction with a slow manual turn.
- Verify AS5600 zero and disagreement flag.
- Command small steering steps; confirm CCW positive.
- Command small drive speed; confirm +x tangential direction.
- Remove command and verify watchdog hold/stop.

### Three Modules

- Confirm module IDs are not swapped.
- Command pure `+x`, `+y`, and `+ωz` at low speed.
- Verify all wheels point consistently and no module faults.
- Test joystick override and E-Stop.

## 4. Floor Bring-Up

1. Low-speed straight.
2. Low-speed rotate.
3. Odometry calibration: straight 3 m and multiple turns.
4. E-Stop stopping distance.
5. Manual field-centric with known heading.
6. Ramp approach; no lateral correction on the ramp.
7. Fence approach from several angles.

Each step has a spotter and a defined stop condition.

## 5. Gripper

1. No-load valve timing.
2. Representative block pick/hold.
3. Carry at low speed.
4. Release inside an allowed zone.
5. Handover chord rehearsal.
6. Power-loss/pressure-loss test once `OD-04` is resolved.

## 6. Match

### Before

- Charge and inspect batteries.
- Verify firmware/config profile.
- Verify E-Stop and re-arm.
- Verify block count and Mustika exclusivity.
- Remove laptop/host if required by the rules.

### During

- Manual always wins.
- Use Retry only after the robot is in a safe pose.
- Never release Mustika without the visual-support check and 300 ms chord.

### After

- Record result, faults, and log artifacts.
- Do not reuse a config without recording the match conditions.

## 7. Recovery

| Symptom | First action | Do not |
|---------|--------------|--------|
| Module stale | Stop, inspect UART/power | Keep driving to "see if it recovers" |
| E-Stop latched | Release physically, neutral, re-arm | Bypass in software |
| Pose invalid | Stop auto, switch manual | Trust a stale pose |
| Gripper uncertain | Hold safe state | Trigger repeated releases |
| Fence event | Stop and inspect pose | Ignore and push inward |

## 8. Retry

Retry cancels macros and navigation, keeps held blocks, resets Mustika status, and
requires an operator pose/resume confirmation. It never physically releases a
held object.
