# Message fields and states

## `GripperState`

Identity and timing:

| Field | Type | Unit/values | Meaning |
|---|---|---|---|
| `header` | `std_msgs/Header` | ROS time/frame | Publication metadata |
| `model` | `string` | Model name | Configured product |
| `task_resource` | `string` | GPIO name | Task opening resource, including any configured prefix |
| `firmware` | `string` | Version or empty | Reported firmware identity |
| `device_profile_revision` | `string` | Revision | Device mapping revision |
| `finger_profile_name` | `string` | Profile name | Selected finger configuration |
| `finger_profile_revision` | `string` | Revision | Finger-profile revision |
| `sample_sequence` | `uint64` | Counter | Physical I/O sample sequence |
| `received_time` | `builtin_interfaces/Time` | ROS time | Host receive time of the sample |
| `sample_age` | `builtin_interfaces/Duration` | Duration | Time since the sample arrived, measured with a clock unaffected by system-time changes; -1 second if unknown |

Measurements and validity:

| Field | Type | Unit/values | Meaning |
|---|---|---|---|
| `task_aperture_valid` | `bool` | Boolean | Whether `task_aperture` is a measurement |
| `task_aperture` | `float64` | m | Finger-dependent aperture or external diameter |
| `task_velocity_valid` | `bool` | Boolean | Whether `task_velocity` is a measurement |
| `task_velocity` | `float64` | m/s | Task-coordinate velocity |
| `physical_joint_name` | `string` | URDF joint name | Primary physical finger joint, including its prefix |
| `physical_position_valid` | `bool` | Boolean | Whether physical joint position is valid |
| `physical_position` | `float64` | m for 2FG, rad for RG/3FG | Position of the primary URDF joint from the same sample as task aperture |
| `physical_velocity_valid` | `bool` | Boolean | Whether physical joint velocity is valid |
| `physical_velocity` | `float64` | m/s for 2FG, rad/s for RG/3FG | Velocity of the primary URDF joint |
| `mechanism_dimension` | `uint8` | Dimension enum | None, linear, or angular |
| `mechanism_position_valid` | `bool` | Boolean | Whether mechanism position is valid |
| `mechanism_position` | `float64` | m or rad | Raw mechanism coordinate |
| `mechanism_velocity_valid` | `bool` | Boolean | Whether mechanism velocity is valid |
| `mechanism_velocity` | `float64` | m/s or rad/s | Raw mechanism velocity |
| `force_valid` | `bool` | Boolean | Whether `force` is a measurement |
| `force` | `float64` | N | Signed device force for 2FG; estimated closing force for RG2-FT (positive in compression). Use only when `force_valid` is true. |
| `busy` | `bool` | Boolean | Device reports active operation |
| `grip_detected` | `bool` | Boolean | Device reports a detected grip |
| `realtime_force_control_available` | `bool` | Boolean | Backend accepts 2FG closing-force approaches; not an accuracy claim |

RG safety state:

| Field | Meaning |
|---|---|
| `safety_status_valid` | Whether all following safety fields are available |
| `safety_1_pushed` / `safety_2_pushed` | Current physical switch state |
| `safety_1_triggered` / `safety_2_triggered` | Latched switch-trigger state |
| `safety_dc_error` | Safety DC error; physical power cycle required |

Session, fault, and counters:

| Field | Type | Meaning |
|---|---|---|
| `connection_state` | `uint8` | Connection-state enum |
| `active_mode` | `uint8` | Backend control mode |
| `firmware_qualification` | `uint8` | Firmware qualification enum |
| `mapping_validity` | `uint8` | Coordinate-mapping validity enum |
| `mapping_source` | `uint8` | Mapping-source enum |
| `fault_source` | `uint8` | Fault-source enum |
| `fault_code` / `fault_message` | `uint16` / `string` | Current fault identity and description |
| `successful_cycles` / `failed_cycles` | `uint64` | Physical I/O cycle counters |
| `missed_deadlines` | `uint64` | Worker deadline misses |
| `watchdog_stops` | `uint64` | Stops requested by the watchdog |
| `reconnects` | `uint64` | Successful reconnect count |
| `last_cycle_duration` | `float64` | Last physical I/O cycle duration, s |

| Enum | Values |
|---|---|
| Dimension | `DIMENSION_NONE=0`, `DIMENSION_LINEAR=1`, `DIMENSION_ANGULAR=2` |
| Connection | `UNKNOWN=0`, `DISCONNECTED=1`, `CONNECTING=2`, `IDLE=3`, `ACTIVE=4`, `RECOVERING=5`, `FAULTED=6` |
| Firmware | `UNKNOWN=0`, `QUALIFIED=1`, `UNSUPPORTED=2` |
| Mapping validity | `MISSING=0`, `VALID=1`, `INVALID=2` |
| Mapping source | `UNKNOWN=0`, `DEVICE_MEASURED=1`, `DEVICE_COMPENSATED=2`, `DECLARATIVE=3` |
| Fault source | `NONE=0`, `HOST=1`, `TRANSPORT=2`, `PROTOCOL=3`, `DEVICE=4` |

## `RealtimeCommand`

| Field | Type | Unit/values | Requirement |
|---|---|---|---|
| `header` | `std_msgs/Header` | ROS time | Motion needs a nonzero, fresh stamp |
| `mode` | `uint8` | `POSITION=0`, `VELOCITY=1`, `FORCE_POSITION=2`, `FORCE_VELOCITY=3`, `STOP=255` | Selects how the command is interpreted |
| `task_position` | `float64` | m | External aperture for 2FG7, 2FG14, RG2 and RG6. For RG2-FT, use the device-reported opening between the fitted fingertips. |
| `task_velocity` | `float64` | m/s | 2FG: nonnegative approach speed limit in position modes; signed aperture speed in velocity modes |
| `mechanism_angular_velocity` | `float64` | rad/s | RG2, RG6 and RG2-FT: mechanism speed in `VELOCITY` mode. Positive opens; negative closes. |
| `force` | `float64` | N | 2FG: closing-force target. RG2/RG6: force setting for position control. RG2-FT: closing-force target after contact. |

All motion modes are streaming interfaces. Refresh commands before the receipt
timeout. Use one motion publisher per gripper.

### Stop before starting another move

**Use the realtime Stop service.** Support any held workpiece first. This
software command is not an emergency stop.

1. Stop publishing motion, including timer-driven repeats.
2. Call the active controller's Stop service. In the root namespace, run
   `ros2 service call /realtime_controller/stop std_srvs/srv/Trigger '{}'`.
   For a gripper in `/left`, use `/left/realtime_controller/stop`.
3. Keep the successful reply's `message`. It identifies your queued Stop;
   it does not mean the fingers have stopped. Call
   `ros2 service call /realtime_controller/stop_status std_srvs/srv/Trigger '{}'`
   in the same namespace. This call does not send another Stop. Wait for
   `success: true` **and the same message**. Compare the whole value; do not
   parse it. A different receipt belongs to a different request.
4. On the controller's `state` topic, check for new, fault-free samples with
   advancing `sample_sequence`, recent
   `sample_age`, idle mode, and stationary fingers. If velocity is unavailable,
   compare valid aperture readings across new samples. Do not use the
   publication timestamp or an unchanged command counter as proof of standstill.
   Check `stop_status` again after those samples. If motion resumes or the
   receipt changes, do not start a move on the strength of the earlier reply.
5. Send a newly stamped command only when you want to move again. If you send
   a single message, wait for the command publisher to match the controller's
   renewed subscription first. The controller
   discards jogs sent while it waits for Stop. If feedback is missing or the
   request fails, keep motion off. Restore feedback and resolve any fault
   before requesting Stop again.

On physical RG grippers, the reported speed can be nonzero at rest. The
controller checks the measured angle and opening for at least 250 ms.
Readings may alternate between two adjacent values. Further travel
invalidates the Stop. Speed alone cannot confirm a Stop, but a reading
above the following limit in either direction prevents confirmation:

| Model | Maximum speed reading at rest |
|---|---:|
| RG2 | 0.008 rad/s |
| RG6 | 0.003 rad/s |
| RG2-FT | 0.010 rad/s |

The command topic still accepts `STOP` for existing clients. It keeps only
the latest unread command. Publishing `STOP` and then motion back-to-back
does **not** guarantee the controller saw Stop between them.

### Force control by model

**RG2 and RG6:** Set a positive force in `POSITION` mode. The conventional
[default force](../../onrobot_gripper_rviz_plugins/README.md) at 0 N does
not apply here. In `VELOCITY` mode, command the angular speed directly.

**RG2-FT:** Use `POSITION` or `VELOCITY` to close with a 3-40 N force
target on hardware or with the dedicated Isaac bridge. In `VELOCITY`, 0 N
requests speed only. Opening or using the Stop service ends a force hold. The fake
backend models unloaded motion, not contact. See
[RG2-FT control](../../onrobot_rg2ft/README.md#control-the-gripper).

**2FG7 and 2FG14:** Only these models use `FORCE_POSITION` and
`FORCE_VELOCITY`. Check `GripperState.realtime_force_control_available`
before sending either mode. Fake approach motion does not produce contact or
measured force. The 2FG Isaac joint bridge does not regulate force. See the
[2FG force controls](../../onrobot_gripper_rviz_plugins/README.md#2fg-closing-force-grip)
for hold and Stop behavior.

The 2FG panel uses a positive force target. Direct clients must follow these
model and firmware limits:

- On 2FG7 firmware 1.0.34 and newer, a client can request zero. Opening ignores
  force; closing uses at least 30 N.
- Earlier supported 2FG7 firmware requires at least 30 N.
- 2FG14 requires at least 40 N.

All targets must stay within the live force limit.
Zero force is not a Stop command. Use **Center / stop** or the
[Stop service](#stop-before-starting-another-move).

## `RealtimeState`

| Field group | Fields | Unit/meaning |
|---|---|---|
| Observation age | `sample_sequence`, `sample_age` | Primary observation counter and age at publication; independent of message frequency |
| Mode | `active_mode`, `realtime_active`, `faulted` | Idle/position/velocity/force mode and controller health |
| Linear mechanism | `mechanism_linear_position_valid`, `mechanism_linear_position`, `mechanism_linear_velocity_valid`, `mechanism_linear_velocity` | m and m/s; used by 2FG |
| Angular mechanism | `mechanism_angular_position_valid`, `mechanism_angular_position`, `mechanism_angular_velocity_valid`, `mechanism_angular_velocity` | rad and rad/s; used by RG |
| Task | `task_position_valid`, `task_position`, `task_velocity_valid`, `task_velocity` | m and m/s |
| Force | `force_valid`, `force` | N when available |
| Health | `successful_cycles`, `failed_cycles`, `missed_deadlines`, `watchdog_stops`, `requested_command_sequence`, `applied_command_sequence`, `reconnects`, `last_cycle_duration` | Worker/session counters and seconds |

`active_mode` values are `IDLE=0`, `POSITION=1`, `VELOCITY=2`,
`FORCE_POSITION=3`, and `FORCE_VELOCITY=4`. Numeric placeholders are not
measurements unless their corresponding validity flag is true.

`header.stamp` is the publication time. Check `sample_age` as well as validity:
publishing the same observation again does not make it fresh. Sequence zero or
a negative age means no usable observation is available. Add elapsed time since
receipt when deciding whether a cached message is still recent enough to use.

For the source of force values, signed feedback and cached identity, see the
[message package](../../onrobot_gripper_msgs/README.md). The installed definitions
are also available with `ros2 interface show onrobot_gripper_msgs/msg/GripperState`.
