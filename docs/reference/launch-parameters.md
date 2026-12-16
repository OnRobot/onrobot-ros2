# Launch parameters

## Interactive showcase

`onrobot_gripper_demos/showcase.launch.py` is the recommended user entry point.

| Parameter | Default | Allowed/applicable values | Required when | Description |
|---|---|---|---|---|
| `model` | `2fg7` | `2fg7`, `2fg14`, `rg2`, `rg6`, `rg2ft`, `3fg15`, `3fg25`, `vg10`, `vgc10` | Always | Select product; three-finger and vacuum control are for evaluation |
| `control` | `conventional` | `conventional`, `realtime` | Always | 3FG and vacuum models accept conventional only |
| `backend` | `real` | `real`, `fake`, `isaac` | Always | 3FG Isaac supports unloaded Move only; RG2-FT uses TCP for real hardware |
| `fake_motion_mode` | `auto` | `auto`, `unloaded`, `instant` | Fake backend | `auto` uses unloaded motion unless a fixed speed is set; `instant` preserves the earlier behavior without acceleration or braking |
| `host` | `127.0.0.1` | Address/hostname | Real backend | Modbus TCP endpoint |
| `port` | `502` | Configured TCP port | Real backend | Modbus TCP port |
| `transport` | `tcp` | `tcp`, `rtu` | Real backend | Select Modbus TCP or direct serial RTU |
| `serial_device` | `/dev/ttyUSB0` | Device path | RTU | Serial adapter; prefer `/dev/serial/by-id/...` |
| `baud_rate` | `1000000` | `115200`, `1000000` | RTU | Serial baud rate |
| `rtu_parity` | `even` | `even` | RTU | Fixed OnRobot 8E1 framing |
| `slave_id` | `65` | `65`, `66`, `67` | RTU | Modbus address matching the mounting position |
| `connect_timeout_ms` | `1000` | Positive ms | Real backend | Connection timeout |
| `read_timeout_ms` | `1000` | Positive ms | Real backend | Read-response timeout |
| `write_timeout_ms` | `1000` | Positive ms | Real backend | Write-response timeout |
| `realtime_update_rate_hz` | `auto` | Positive rate or `auto` | Parallel grippers | `auto` selects a conservative 50 Hz hardware exchange rate |
| `controller_manager_update_rate_hz` | `100` | Positive Hz | Parallel grippers | `ros2_control` update rate |
| `state_publish_rate_hz` | `100` | Positive Hz | Parallel grippers | Typed and realtime state publication rate |
| `gripper_stall_timeout_s` | `2.0` | Positive seconds | Conventional control | Low-velocity duration before contact stall |
| `start_rviz` | `true` | `true`, `false` | No | Start the configured RViz view |
| `namespace` | empty | ROS namespace | Multiple instances | Scope controller interfaces |
| `frame_prefix` | empty | TF-safe prefix | Multiple instances | Prevent TF name collisions |
| `fingertip_position` | `auto` | `auto`, `1`, `2`, `3` | 3FG | Select mounting; it must match the device when using real hardware |

Both `showcase.launch.py` and `three_finger_showcase.launch.py` use fingertip
position 2 for 3FG15 and position 3 for 3FG25 when `fingertip_position:=auto`.
For the real backend, an explicit position must match the physical mounting and
tip selection. With `configuration_mismatch_policy:=update` (the default),
the driver updates differing device settings and logs a warning. Use `reject`
to stop the launch on a mismatch instead.
3FG support is for evaluation only: conventional real control, unloaded fake motion
and [Isaac Move control](../../onrobot_gripper_isaac/README.md#3fg15-and-3fg25-unloaded-motion).
The supported release set is 2FG7, 2FG14, RG2, RG6 and RG2-FT.

RG2-FT accepts 20-100 Hz hardware exchange, defaulting to 50 Hz, and at most
100 Hz state publication. It requires TCP and slave ID 65. See the
[RG2-FT guide](../../onrobot_rg2ft/README.md) for native-width units and modes.

The 3FG showcase forwards the connection settings for TCP or RTU.
Its conventional controller runs at 100 Hz; parallel-gripper realtime rate
settings do not apply.

The showcase also accepts the parallel-gripper `supply_power_w`,
`conventional_speed_percent`, `fake_motion_speed_m_s`, `fake_stall`,
`visual_detail`,
`isaac_joint_commands_topic`,
`isaac_joint_states_topic`, `isaac_state_timeout_ms` and `use_sim_time`
options described below. Inspect the installed entry point with:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py --show-args
```

For controllers that advertise conventional speed support, the RViz
Conventional Control panel sends a per-goal m/s speed instead. The native
`conventional_speed_percent` parameter remains available for goals that omit velocity.
The launch argument supplies the initial value; runtime changes apply to future
goals only. See the [speed panel guide](../realtime-control.md#conventional-2fg-speed-panel).

## Headless parallel-gripper bringup

`onrobot_gripper_bringup/gripper.launch.py` accepts:

| Parameter | Default | Allowed/applicable values | Description |
|---|---|---|---|
| `model` | `2fg7` | `2fg7`, `2fg14`, `rg2`, `rg6`, `rg2ft` | Select product |
| `backend` | `real` | `real`, `fake`, `isaac` | Select device backend |
| `host` | `127.0.0.1` | Address/hostname | Real Modbus TCP endpoint |
| `port` | `502` | Configured TCP port | Real Modbus TCP port |
| `transport` | `tcp` | `tcp`, `rtu` | Select real-hardware transport |
| `serial_device` | `/dev/ttyUSB0` | Device path | RTU serial adapter |
| `baud_rate` | `1000000` | `115200`, `1000000` | RTU baud rate |
| `rtu_parity` | `even` | `even` | OnRobot 8E1 framing |
| `slave_id` | `65` | `65`, `66`, `67` | RTU device address |
| `connect_timeout_ms` | `1000` | Positive ms | Connection timeout |
| `read_timeout_ms` | `1000` | Positive ms | Read-response timeout |
| `write_timeout_ms` | `1000` | Positive ms | Write-response timeout |
| `namespace` | empty | ROS namespace | Scope one gripper instance |
| `controller_manager` | empty | Service name | Empty selects the namespace-specific controller manager |
| `frame_prefix` | empty | TF-safe prefix | Prefix every published TF frame |
| `publish_base_frame` | `true` | `true`, `false` | Publish a fixed parent transform |
| `base_parent_frame` | `world` | TF frame | Parent used when base publication is enabled |
| `start_realtime_controller` | `false` | Boolean | Activate the realtime controller and leave the conventional controller inactive |
| `realtime_update_rate_hz` | `auto` | Positive rate or `auto` | `auto`: conservative 50 Hz hardware exchange rate |
| `controller_manager_update_rate_hz` | `100` | Positive Hz | `ros2_control` update rate |
| `state_publish_rate_hz` | `100` | Positive Hz | Typed and realtime state publication rate |
| `gripper_stall_timeout_s` | `2.0` | Positive seconds | Conventional action stall interval |
| `supply_power_w` | `48` | `0` or `14-48` | 2FG only; zero preserves the device setting |
| `conventional_speed_percent` | `50` | `1-100` | 2FG only; initial native conventional speed for commands that omit velocity |
| `visual_detail` | `detailed` | `detailed`, `low` | 2FG7 only; selects the body visual mesh without changing collisions or kinematics |
| `fake_motion_mode` | `auto` | `auto`, `unloaded`, `instant` | Approximate unloaded motion by default; see [fake motion](../../onrobot_gripper_hardware/README.md#fake-motion) for instant-mode behavior |
| `fake_motion_speed_m_s` | `0.0` | Nonnegative m/s | Fixed conventional speed for parallel-gripper tests; a positive value works with `auto` or `instant`, but not `unloaded` |
| `fake_stall` | `0` | `0`, `1` | Prevent conventional fake motion on any parallel gripper for controller tests |
| `isaac_joint_commands_topic` | `isaac_joint_commands` | Topic name | Isaac command topic |
| `isaac_joint_states_topic` | `isaac_joint_states` | Topic name | Isaac feedback topic |
| `isaac_state_timeout_ms` | `250` | Positive ms | Maximum accepted Isaac feedback age |
| `use_sim_time` | `false` | Boolean | Automatically enabled for Isaac |

## MoveIt example

| Parameter | Default | Allowed values | Description |
|---|---|---|---|
| `model` | `2fg7` | `2fg7`, `2fg14`, `rg2`, `rg6` | Select product |
| `backend` | `fake` | `fake`, `real` | Select execution backend |
| `host` | `127.0.0.1` | Address/hostname | Real Modbus TCP endpoint |
| `port` | `502` | Configured TCP port | Real Modbus TCP port |

Launch arguments select the model, connection and components to start. RViz panel settings such as
`action_name`, `limits_topic`, `gripper_state_topic`,
`controller_manager_service`, `realtime_command_topic`, and
`realtime_state_topic` configure where a panel connects; they are saved in the
RViz configuration and are not launch arguments of `showcase.launch.py`.
The Three-Finger Control panel additionally saves
`three_finger_command_topic` and `three_finger_default_force_percent`; its
relative defaults are `diameter_controller/commands`,
`three_finger_limit_broadcaster/values`, and
`gripper_state_broadcaster/state`. Use the panel's `OnRobot panel settings`
entry to route a panel in a namespaced or remapped 3FG setup.

For a complete 200 Hz USB example, see
[realtime setup](../../GETTING_STARTED.md#5-use-realtime-position-and-velocity-control).
The default TCP host is loopback, not the Compute Box factory address;
use `host:=192.168.1.1` unless its address was changed.

## RG2-FT sensor collector

`onrobot_rg2ft_sensor/collect.launch.py` has its own startup-only parameters.
Collection is read-only by default; `enable_sensor_settings:=true` permits
explicit zero/unzero requests. See the [collector parameter table](../../onrobot_rg2ft_sensor/README.md#parameters-and-timing)
and [service prerequisites](../../onrobot_rg2ft_sensor/README.md#explicit-forcetorque-zeroing).

### RG2-FT motion timing and IMU view

`motion_feedback_timeout_ms` sets the RG2-FT host motion-feedback timeout
(default 500 ms, range 100-1000 ms). It does not change sensor acquisition rates
or the velocity command watchdog. The showcase also accepts `visualize_imu`
(default `false`) and `imu_ignore_yaw` (default `true`). See the
[RG2-FT guide](../../onrobot_rg2ft/README.md#show-imu-tilt-in-rviz) before using
this relative pose view.

On real RG2-FT motion launches, `enable_sensor_settings:=true` enables F/T
zero/unzero services and the RViz proximity-offset controls. Its default is
`false`. `zero_force_torque_on_start:=true` also enables settings and requests
one F/T zero after startup checks; its default is `false`. These options are
unavailable with fake hardware. See [zeroing prerequisites](../../onrobot_rg2ft/README.md#zero-fingertip-forcetorque).
