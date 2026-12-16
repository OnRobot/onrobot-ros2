# ROS interface reference

Names below are defaults without a namespace. With `namespace:=left`, relative
controller interfaces and diagnostics resolve below `/left`. The state
broadcaster's `diagnostics_topic` parameter can select another remappable name.

## 2FG and RG interfaces

| Interface | Type | Direction | Available when | Purpose |
|---|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | Published | All control modes | Physical finger joints |
| `/gripper_state_broadcaster/state` | `onrobot_gripper_msgs/msg/GripperState` | Published | All control modes | Semantic device, connection, validity, fault, and health state |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Published | All control modes | Standard ROS diagnostics |
| `/parallel_gripper_limit_broadcaster/values` | `control_msgs/msg/Float64Values` | Published | All control modes | Minimum and maximum task aperture in metres |
| `/gripper_controller/gripper_cmd` | `control_msgs/action/ParallelGripperCommand` | Action server | Conventional controller active | Standard aperture and maximum-effort command |
| `/gripper_controller/stop` | `std_srvs/srv/Trigger` | Service server | Conventional controller active | Request Stop with or without an active goal |
| `/realtime_controller/command` | `onrobot_gripper_msgs/msg/RealtimeCommand` | Subscribed | Realtime controller active | Streaming position, velocity, supported 2FG force approach, or Stop |
| `/realtime_controller/state` | `onrobot_gripper_msgs/msg/RealtimeState` | Published | Realtime controller active | Realtime mode, measurements, validity, and counters |
| `/realtime_controller/stop` | `std_srvs/srv/Trigger` | Service server | Realtime controller active | [Recommended way to stop before the next move](messages.md#stop-before-starting-another-move) |
| `/realtime_controller/stop_status` | `std_srvs/srv/Trigger` | Service server | Realtime controller active | Read the last confirmed service Stop receipt; does not command motion |
| `/recovery_controller/recover` | `std_srvs/srv/Trigger` | Service server | Bringup active | Queue explicit fault recovery |

`ParallelGripperCommand.command.position` is a one-element array of task
aperture in metres; `command.name` is `[grip_stroke]`.
`command.effort` is an optional one-element array of requested maximum effort in newtons. The backend
supplies valid aperture limits; applications must not infer them from the model
name. Supported 2FG conventional controllers accept one positive maximum
aperture speed in `command.velocity` (m/s). See the
[action reference](../../onrobot_gripper_controllers/README.md) for the conversion
and the behavior when velocity is omitted. Other conventional controllers reject nonempty velocity.

The conventional controller exposes `conventional_speed_control` as a fixed
capability flag and `conventional_speed_percent` as an integer
setting in the range 1-100. Runtime parameter updates are supported only when the
capability is true, affect future goals, and are rejected while motion or a
Stop handoff is active. The 2FG conventional RViz panel sends an explicit
per-goal SI speed instead; see the
[speed panel guide](../realtime-control.md#conventional-2fg-speed-panel).

## Model-specific meaning

| Family | `grip_stroke` | Mechanism state | Realtime velocity | Additional state |
|---|---|---|---|---|
| 2FG | External task aperture, m | Linear position/velocity, m and m/s | Task-aperture velocity, m/s | Force when supplied by the backend |
| RG2 and RG6 | Compensated external task aperture, m | Angular position/velocity, rad and rad/s | Mechanism angular velocity, rad/s | Two safety switches and safety DC error on hardware |
| RG2-FT | Device-reported fingertip opening, m | Angular position/velocity, rad and rad/s | Mechanism angular velocity, rad/s | Safety switches, closing force and [fingertip and IMU data](#rg2-ft-control-and-sensors) |

## 3FG evaluation interfaces

The 3FG ROS interfaces below are available for evaluation only.

| Interface | Type | Direction | Purpose |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | Published | Coupled `finger_angle` state |
| `/three_finger_limit_broadcaster/values` | `control_msgs/msg/Float64Values` | Published | Minimum and maximum external diameter in metres |
| `/diameter_controller/commands` | `std_msgs/msg/Float64MultiArray` | Subscribed | External-diameter position command in metres |
| `/diameter_controller/command` | `onrobot_gripper_msgs/action/ThreeFingerCommand` | Action server | External/internal Move or Grip, with completion feedback |
| `/diameter_controller/state` | `onrobot_gripper_msgs/msg/ThreeFingerState` | Published | Both diameters and limits, motion and grip flags |
| `/diameter_controller/stop` | `std_srvs/srv/Trigger` | Service server | Stop the current operation |

The 3FG launch also starts `/gripper_state_broadcaster/state` and `/diagnostics`.
Use their validity flags: 3FG force is a diagnostic percentage, not a measured
Newton value. The 3FG packages do not expose `ParallelGripperCommand` or
realtime control.
See [three-finger conventional control](../../onrobot_gripper_controllers/README.md#three-finger-conventional-control)
for action examples and the meaning of Move, Grip and the force percentage.

With the Isaac backend, `grip_supported` is false and Grip requests are rejected.
`move_obstructed` reports a stopped Move that could not reach its target.
Force readings remain unavailable. Use `/recovery_controller/recover` after
restoring interrupted simulation feedback, then send a new Move.

## Isaac bridge interfaces

| Interface | Type | Direction from ROS hardware adapter | Default | Configuration input |
|---|---|---|---|---|
| Standalone joint drive | `onrobot_gripper_msgs/msg/IsaacJointDriveCommand` | Published | `isaac_joint_commands/drive` | `isaac_joint_commands_topic` + `/drive` |
| Standalone drive Stop status | `onrobot_gripper_msgs/msg/IsaacJointDriveStopState` | Subscribed | `isaac_joint_commands/stop_state` | `isaac_joint_commands_topic` + `/stop_state` |
| Legacy direct joint commands | `sensor_msgs/msg/JointState` | Published for legacy peers | `isaac_joint_commands` | `isaac_joint_commands_topic` |
| Isaac joint state | `sensor_msgs/msg/JointState` | Subscribed | `isaac_joint_states` | `isaac_joint_states_topic` |
| Native controller commands, including RG2-FT | `onrobot_gripper_msgs/msg/ConventionalSimCommand` | Published | `isaac_conventional_commands` | `isaac_conventional_commands_topic` |
| Native controller state, including RG2-FT | `onrobot_gripper_msgs/msg/ConventionalSimState` | Subscribed | `isaac_conventional_states` | `isaac_conventional_states_topic` |
| 3FG Isaac commands | `onrobot_gripper_msgs/msg/ThreeFingerSimCommand` | Published | `isaac_three_finger_commands` | `isaac_three_finger_commands_topic` |
| 3FG Isaac state | `onrobot_gripper_msgs/msg/ThreeFingerSimState` | Subscribed | `isaac_three_finger_states` | `isaac_three_finger_states_topic` |
| Simulation clock | `rosgraph_msgs/msg/Clock` | Subscribed by ROS nodes | `/clock` | `use_sim_time` |

Use a matching ROS adapter and standalone Isaac bridge for confirmed Stop.
The bridge reports the hold position after a physics step, not when it receives
the request. The measured joint state remains an ordinary `JointState`.
For an existing script that sends plain joint targets, start the standalone
bridge with `--legacy-joint-commands`. That mode does not acknowledge Stop.
Application clients should use the [controller Stop service](messages.md#stop-before-starting-another-move).

The 3FG bridge uses its two typed topics instead of the parallel-gripper joint
topics. They carry measured physical angles, command acknowledgements and
session state; applications should use the controller action and state above.

For RG2-FT, use the [dedicated Isaac bridge](../../onrobot_gripper_isaac/README.md#rg2-ft-motion-and-fingertip-sensors)
for conventional and realtime control. For application interfaces, see
[message fields](messages.md) and [launch parameters](launch-parameters.md).

MoveIt uses a separate `/physical_gripper_controller/gripper_cmd` action
with physical-joint coordinates, not task aperture. See the
[MoveIt guide](../moveit-integration.md) before choosing an action endpoint.

## Updating existing integrations

Task opening uses a `ros2_control` GPIO resource. The names `grip_stroke` and
`grip_diameter` still identify the same command and state interfaces, but they
are no longer URDF joints or entries in `/joint_states`.

Use `GripperState.task_aperture` for external opening in metres, including 3FG
external diameter. Check `task_aperture_valid` and `sample_age` before using it.
The same message includes the primary physical joint's name, position and
velocity, with separate validity flags. These values come from the same hardware
sample. Raw mechanism measurements remain separate fields.

For example, inspect external opening with:

```bash
ros2 topic echo /gripper_state_broadcaster/state --once --qos-reliability best_effort
```

In a subscriber, use `task_aperture` only when `task_aperture_valid` is true and
`sample_age` is within your application's allowed age. Check `task_resource`
to identify `grip_stroke` or `grip_diameter`. Continue to use `/joint_states` for
physical-joint motion and TF.

The empty `task_aperture_link`, `grip_stroke_control_link` and
`grip_diameter_control_link` frames have been removed. Attach tools and displays
to the physical mounting frames instead. Rebuild nodes that use `GripperState`,
`ThreeFingerState` or `RealtimeState` after updating the message package.
`RealtimeState` now includes primary sample identity and age; custom publishers
must supply these fields. Older recordings can still supply physical
joint poses, but their previous message type is not compatible with the updated
state panels. Record new sessions with the updated packages.

For custom `ros2_control` descriptions, follow the
[hardware guide](../../onrobot_gripper_hardware/README.md). Existing action
endpoints, command units, controller switching, Stop and recovery are unchanged.

## RG2-FT control and sensors

RG2-FT uses the same conventional action and realtime command topic as the
other parallel grippers. Its task position is the device-reported fingertip opening;
realtime velocity is angular. See the [RG2-FT guide](../../onrobot_rg2ft/README.md)
for its units, supported modes and launch commands. The motion session also
publishes `rg2ft/state`, `rg2ft/imu_state`, independent left/right wrench topics
and `rg2ft/sensor_settings`. All names are relative to the launch namespace.

Opt-in `rg2ft/zero_force_torque` and `rg2ft/unzero_force_torque` services use
`std_srvs/srv/Trigger`. `rg2ft/set_proximity_offsets` uses
`onrobot_gripper_msgs/srv/SetRg2FtProximityOffsets` with metre units. They share
the motion connection. See [sensor settings](../../onrobot_rg2ft/README.md#zero-fingertip-forcetorque)
for prerequisites and confirmation.

The standalone collector publishes typed sensor state and independent wrench
topics. Its private-node `~/zero_force_torque` and `~/unzero_force_torque`
`std_srvs/srv/Trigger` services require an explicit startup opt-in. See the
[collector guide](../../onrobot_rg2ft_sensor/README.md#explicit-forcetorque-zeroing)
for prerequisites, result semantics and timing limits.
Run this collector separately from the motion driver, with one device owner.
