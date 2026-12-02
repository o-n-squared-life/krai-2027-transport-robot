# ROS 2 And Micro-ROS Interfaces

**Status:** specification. No ROS 2 package is implemented.
**Requirements:** ROS-01 … ROS-07.

## 1. Package Layout

| Package | Responsibility |
|---------|----------------|
| `tr_interfaces` | Messages, services, actions |
| `tr_description` | URDF/Xacro, meshes, joint limits |
| `tr_localization` | EKF configuration and launch |
| `tr_navigation` | Field model adapter, path tracking, Nav2 bridge |
| `tr_gripper` | Gripper status/command adaptation |
| `tr_mission` | Mission orchestration and operator events |

Dependencies point from application packages toward interfaces and domain
adapters. No package may own a second TF source.

## 2. Topics

| Topic | Type | Direction | QoS |
|-------|------|-----------|-----|
| `/cmd_vel` | `geometry_msgs/Twist` | Host → Teensy | Reliable, depth 1, deadline |
| `/wheel/odom` | `nav_msgs/Odometry` | Teensy → host | Best effort or reliable, depth 5 |
| `/imu/data` | `sensor_msgs/Imu` | Teensy → host | Best effort, depth 5 |
| `/tr/joy_override` | `std_msgs/Bool` | Teensy → host | Reliable, depth 1 |
| `/tr/estop_state` | `std_msgs/Bool` | Teensy → host | Reliable, depth 1 |
| `/tr/module_status` | `tr_interfaces/ModuleStatusArray` | Teensy → host | Reliable, depth 1 |
| `/tr/gripper_state` | `tr_interfaces/GripperState` | Teensy → host | Reliable, depth 1 |
| `/tr/gripper_command` | `tr_interfaces/GripperCommand` | Host → Teensy | Reliable, depth 1 |
| `/tr/mission_state` | `tr_interfaces/MissionState` | Host → host | Reliable, depth 1 |

QoS must be tested for actual publisher/subscriber compatibility. A mismatch is a
defect, not an operator workaround.

## 3. Units And Frames

- linear velocity: m/s,
- angular velocity: rad/s,
- angle: rad,
- position: m in ROS, mm only inside field configuration,
- frame IDs: `odom`, `base_footprint`, `base_link`, `imu_link`, module links,
  `gripper_link`.

Every message producer sets `frame_id` and timestamp. Zero timestamps and empty
frames are rejected in tests.

## 4. TF Ownership

```text
odom
 └── base_footprint        (ekf_filter_node only)
      └── base_link        (robot_state_publisher)
           ├── imu_link
           ├── module_1_link
           ├── module_2_link
           ├── module_3_link
           └── gripper_link
```

The micro-ROS node publishes odometry data but never the `odom -> base_footprint`
transform. A launch test or static check must fail if a second publisher appears.

## 5. EKF

Inputs:

- `/wheel/odom` (pose/twist with covariances),
- `/imu/data` (orientation/yaw rate with covariances).

Outputs:

- filtered odometry,
- `odom -> base_footprint` TF.

Initial covariances are configuration. They are not tuned by guessing silently;
the chosen values and rationale are recorded.

## 6. Micro-ROS Non-Blocking Rules

- Executor spin has a bounded time budget.
- Transport reconnect is asynchronous.
- A disconnected agent never blocks the control loop.
- Outgoing telemetry may be dropped rather than delaying control.
- A stale `/cmd_vel` is cancelled locally.
- The node reports link state and dropped-message counters.

## 7. Launch Profiles

| Profile | Contents |
|---------|----------|
| `bench` | micro-ROS optional, no Nav2, RViz2 optional |
| `robot_manual` | micro-ROS, description, EKF, RViz2, rosbag2 |
| `robot_auto` | Above plus navigation and mission |
| `sbc` | Same interfaces as `robot_auto`, no laptop-specific paths |

Profile names and topic contracts must remain stable across laptop and SBC.

## 8. Test Gates

- `colcon build` in Humble Distrobox.
- Interface generation and message round-trip.
- QoS compatibility test.
- TF ownership test.
- EKF replay from a recorded bag.
- Reconnect during active manual control.
- Launch on SBC-compatible paths.
