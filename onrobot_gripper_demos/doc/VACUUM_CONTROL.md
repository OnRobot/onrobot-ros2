# VG10 and VGC10 vacuum control

Control channels A and B independently, or send the same command to both.
VG10 and VGC10 have evaluation support and have been checked over Compute Box
Modbus TCP. Physical Modbus RTU operation still needs device verification.
This control path does not simulate suction or certify payload retention.

## Start the panel

Build and source the workspace with Tool API 1.3.2 or newer. Use only one
application to control the tool. Stop Compute Box webclient commands and
other SDK connections before launching. Use the address of your Compute Box:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=vg10 backend:=real control:=conventional \
  host:=192.168.1.1 port:=502
```

Select `model:=vgc10` for VGC10. The panel shows measured vacuum for each
channel, pump speed and temperature. The target is a percentage of atmospheric
pressure. It is not a force measurement or confirmation that an object is held.

Support the workpiece before pressing **Release**.

- **Grip** starts vacuum regulation at the selected target.
- **Idle** stops pumping without opening the release valve. Vacuum can still leak.
- **Release** vents the selected channel.
- **Both** applies the chosen command to A and B together.

When finished, release both
channels and check that pump speed falls to zero. Closing RViz, stopping the
controller or losing communication does not automatically release vacuum.
This avoids dropping a workpiece merely because ROS stops.

## Match the physical layout

Set `vacuum_layout` in the showcase to a stock layout listed in the
[VG10](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_vg10/README.md) or
[VGC10](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_vgc10/README.md) guide. The default is `sixteen_30` for
VG10 and `three_40_adapter` for VGC10. For a custom layout, use
`vacuum_layout:=custom tool_configuration:=/absolute/path/layout.yaml`.
These settings describe the assembly; they do not move arms or change plumbing.
The VGC10 adapter at 90 degrees joins the channels, so its cups cannot be
controlled as independent A and B circuits.

For manual VG10 arm angles or the VGC10 adapter angle, use the dedicated vacuum launch:

```bash
ros2 launch onrobot_gripper_demos vacuum.launch.py \
  model:=vg10 host:=192.168.1.1 a1_deg:=90 a2_deg:=135
```

Add `start_rviz:=false` for headless use.

The same `layout`, `configuration`, `cup_size_mm`, `a1_deg`, `a2_deg`, `b1_deg`,
`b2_deg` and `adapter_rotation_deg` settings are described in the model guides.
The arms are passive. Their published positions are the configured mounting
angles, not measurements from the device.

Use `namespace:=left_tool prefix:=left_` with the dedicated launch for another
instance. Topics, services and TF stay within the namespace. In the showcase,
use `frame_prefix:=left_` instead of `prefix`.

## Commands and feedback

`vacuum_controller/command` uses `onrobot_gripper_msgs/srv/VacuumCommand`.
The service accepts whole target percentages from 0-80 for Grip. The panel
uses 5-80. Idle and Release require zero in the target field.

| Field | Values |
|---|---|
| `channel` | `0`: A, `1`: B, `2`: both |
| `mode` | `0`: Release, `1`: Grip, `2`: Idle |
| `vacuum_percent` | Whole percentage for Grip; zero otherwise |

For example, request 20% on both channels and then release them after inspection:

```bash
ros2 service call /vacuum_controller/command \
  onrobot_gripper_msgs/srv/VacuumCommand \
  '{channel: 2, mode: 1, vacuum_percent: 20.0}'
ros2 topic echo --once /vacuum_controller/state
# Support the workpiece before releasing it.
ros2 service call /vacuum_controller/command \
  onrobot_gripper_msgs/srv/VacuumCommand \
  '{channel: 2, mode: 0, vacuum_percent: 0.0}'
```

An accepted response means the command was queued. Match its `sequence` with
`applied_command_sequence` in `vacuum_controller/state` to confirm that the
device acknowledged it. `rejected_command_sequence` identifies a request
rejected before sending. A communication fault during a write can leave its
result unknown. Check actual vacuum before sending another command.

The `VacuumState` message contains both channel percentages, electrical values
in A and V, temperature in degrees C and pump speed in rpm. Invalid measurements
are NaN with `feedback_valid=false`. `response_age` and `sample_sequence`
describe responses received by the driver. They do not measure when the Compute
Box or gripper sensors acquired the values. No seal or grip-detected flag is
inferred from pressure.

The hardware uses one background I/O worker. Feedback requests are separated
by `poll_period_ms` (default 50); publication is 20 Hz and controller updates
are 100 Hz. Publication can repeat a sample. `timeout_ms` defaults to 250 and
`state_timeout_ms` to 500. These are communication settings, not realtime motion
rates. There is no vacuum `ParallelGripperCommand` action or realtime jaw mode.

## Recover communication

A transport failure latches a fault and disables commands. Restore the
connection and press **Recover connection**, or call:

```bash
ros2 service call /vacuum_controller/recover std_srvs/srv/Trigger '{}'
```

Recovery checks the device identity and reads feedback. It does not vent,
restart pumping or repeat an earlier command. Wait for `feedback_valid=true`
and `faulted=false`, then send a new request. The recovery sequence and
`recovery_succeeded` fields distinguish a queued request from completed recovery.
Deactivating and reactivating hardware does not clear a latched fault.

A command must reach the device worker within 0.5 seconds of acceptance.
An expired command is rejected; send a new request after checking the connection.
Panel requests also expire two seconds after the click, so a delayed service
cannot start pumping after the panel has timed out. Other clients can set the
optional `expires_at` ROS timestamp, at most five seconds ahead. Computers must
have synchronized clocks. Leaving it zero uses only the normal dispatch timeout
after acceptance.
When switching controllers, first wait for the current command acknowledgement.
A switch attempted during a device write can fail; wait for the result and retry.
The controller manager does not wait for that write to finish.

RTU uses the same interfaces. For an equipped, verified installation, select
`transport:=rtu serial_device:=/dev/ttyUSB0 baud_rate:=115200 slave_id:=65`.
The serial framing is 8E1. VG10/VGC10 RTU support has transport tests but has
not yet been checked on physical hardware.
