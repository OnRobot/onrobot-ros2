# VGP20 control

Control the four vacuum channels through the Compute Box over Modbus TCP.
This evaluation integration provides Grip, Release, measured vacuum and device
status. It does not provide Idle, pump RPM or suction simulation. A separate
[geometry viewer](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_vgp20/README.md) shows the stock assembly.
It requires the matching Tool API 1.3.2 or newer VGP20 headers and library.
Existing VG10/VGC10 interfaces are unchanged.

## Start and release

Use one command owner. Close other applications that command this tool. Support
the workpiece before testing Release. Starting, stopping or recovering this
driver does not release vacuum. Always send Release explicitly and check the
channel readings before leaving a test.

After building and sourcing the workspace:

```bash
ros2 launch onrobot_gripper_demos vgp20_control.launch.py \
  host:=192.168.1.1 port:=502 slave_id:=65
```

The RViz panel shows channels A-D and all-channel controls. It does not show a
3D gripper. Set a whole-number target of 5-60%, then select Grip for the required
channel. The checkbox marks selected channels as required by the device's grip
logic. A command acknowledgement does not confirm grip. Check each channel's
Grip status and vacuum reading. These readings do not establish holding capacity.

Use Release for one channel or All to vent all channels. Release clears the
required-channel setting for the selected channels. Unselected channels keep
their previous commands. A busy tool rejects new Grip requests but accepts an
explicit Release when feedback is healthy.

For headless control, add `start_rviz:=false`. To run a separate instance, use
`namespace:=station_a prefix:=tool_`. The namespace changes ROS topic and service
names; the prefix changes the GPIO resource name. Simulation backends are not
supported by this launch.

## Commands and state

These examples address an instance without a namespace. Release can drop an
unsupported object, so support the workpiece first.

```bash
# Grip on channel C at 20%. Channels A, B and D are unchanged.
ros2 service call /vgp20_controller/command \
  onrobot_gripper_msgs/srv/Vgp20Command \
  '{channel: 2, mode: 2, vacuum_percent: 20.0, require_grip: true}'

ros2 topic echo /vgp20_controller/state --once

# Release all four channels.
ros2 service call /vgp20_controller/command \
  onrobot_gripper_msgs/srv/Vgp20Command \
  '{channel: 4, mode: 1, vacuum_percent: 0.0, require_grip: false}'
```

The service uses channels A=0, B=1, C=2, D=3 and ALL=4. Modes are RELEASE=1
and GRIP=2; mode 0 is invalid. Do not send a VG10/VGC10 `VacuumCommand` to this
service. Its channel and mode meanings differ.

An accepted response means the request was queued. Compare its `sequence` with
`applied_command_sequence` or `rejected_command_sequence` in `Vgp20State`.
Applied means the device acknowledged the command, not that vacuum was reached.
Rejected means the driver did not send it. If a fault occurs without either
result, the command may have reached the device. Check vacuum before sending
another command.
RViz keeps the matching command result when measurements expire. Expired
readings show `N/A`, and Grip and Release require fresh, healthy feedback.
Requests expire after 0.5 seconds before dispatch. An optional `expires_at`
also limits time spent waiting for the service; it must use the same ROS clock.
The driver never retries an uncertain write automatically.

`Vgp20State` contains four vacuum readings, grip and release status per channel,
busy and supply/Quick Changer fault flags, pump and electronics currents, supply
voltages and temperature. Vacuum is a positive percentage relative to atmospheric
pressure. Current is in A, voltage in V and temperature in degrees C.
`feedback_valid` applies to all these readings and device flags. Invalid numeric
readings are NaN, and invalid channel statuses are `STATUS_UNAVAILABLE` (255).
`response_age` measures time since the SDK received the response. The controller
sets `header.stamp` to system time when it calculates that age. Consumers add
elapsed delivery time, then use a steady clock to track local age. Keep host
clocks synchronized when displaying state on another machine. The VGP20 GPIO
field `response_received_steady_s` carries the host steady-clock receipt time.
Custom VGP20 control descriptions using the earlier `response_age` GPIO field
must update that field together with the hardware and controller.

## Connection and recovery

Polling defaults to 50 ms; feedback expires after 500 ms. The connection timeout
is 250 ms. Configure these with `poll_period_ms`, `state_timeout_ms` and
`timeout_ms`. The state timeout must exceed the polling period. The controller
publishes state at 20 Hz by default.
The controller and panel require feedback younger than 500 ms, even if a longer
hardware state timeout is configured.
Connection diagnostics are published once per second on `diagnostics`, relative
to the launch namespace. They distinguish unavailable feedback from a device or
communication fault. The controller's `diagnostics_topic` parameter can change
that topic.

On a fault, commands are disabled. Check the device and connection, then use
Recover connection in the panel or call:

```bash
ros2 service call /vgp20_controller/recover std_srvs/srv/Trigger '{}'
```

The service queues recovery. Wait for `completed_recovery_sequence` to match
`requested_recovery_sequence`, with `recovery_succeeded: true`. Recovery needs
a fresh, healthy device response. It leaves vacuum unchanged and does not repeat old
commands. Wait for the command service to become available again before sending
a new request. If a command result is unknown, check
the actual vacuum before sending another one.
