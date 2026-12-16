# OnRobot gripper messages

This package defines the model-neutral ROS 2 interfaces used when standard
joint state and gripper actions cannot express the complete device state.

- `GripperState` reports task aperture, raw mechanism state, connection and
  firmware status, mapping identity, validity flags, faults, and health
  counters. For RG models it also reports both safety-switch channels and the
  safety DC-error flag; `safety_status_valid=false` means unavailable rather
  than clear.
- `RealtimeCommand` carries semantic position, velocity, and force commands.
- `ContactSpans` reports external (inner contact faces) and internal (outer
  contact faces) distances separately, with validity, data source and primary
  sample identity. It does not change `GripperState.task_aperture` or select a
  grip direction.
- `RealtimeState` reports the active realtime mode, independently valid task
  and mechanism observations, primary sample identity/age, and session counters.
  See the [message reference](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/reference/messages.md#realtimestate).
- `RecoveryState` identifies each recovery request, whether the backend accepted
  it, and its final result. See [state and recovery](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/state-diagnostics-and-recovery.md)
  for request matching and validity rules.

All linear quantities use metres and metres per second. Angular quantities use
radians and radians per second. Consumers must inspect each validity flag; a
numeric value paired with `false` is a placeholder, not a measurement.

`GripperState.realtime_force_control_available` reports whether the selected
backend accepts the two 2FG closing-force modes. Check this flag together with
freshness, mapping and fault state. It does not certify measured force accuracy.
Fake kinematics can accept these commands without a contact model; in that case
`force_valid` is false and `grip_detected` remains false.

Normal open/close and planned aperture commands use
`control_msgs/action/ParallelGripperCommand`. These messages complement that
standard interface rather than replace it.

## RG2-FT sensor collection

`Rg2FtState`, `Rg2FtSensorHealth`, `Rg2FtForceTorque` and `Rg2FtProximity`
provide independent sensor readings, validity, ages measured with a steady
clock and recording identity. Existing gripper interfaces are unchanged. See the
[collector guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft_sensor/README.md)
for units, unavailable values, freshness and sensor-frame limitations.

The motion driver also publishes `Rg2FtSensorSettings`, with saved proximity
offsets in metres, readback age and operation availability. The
`SetRg2FtProximityOffsets` service takes both offsets in metres and reports
success only after matching readback. See the
[RG2-FT motion guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md#fingertip-force-and-torque-in-rviz)
for enabling settings, valid ranges and startup F/T zeroing.

## Contact spans

`GripperStateBroadcaster` publishes `~/contact_spans` with sensor-data QoS.
Real 2FG conventional feedback supplies both spans in the same primary sample.
Internal feedback is unavailable during realtime exchange; internal limits
remain connection/configuration data, not measurements. Faults invalidate them.
Backends without internal-span support report it as invalid. If the source is
unavailable, it is `SOURCE_UNKNOWN`. Do not infer a device measurement from a
configured planning profile. Check `sample_age` and `sample_sequence`, since
publishing a cached sample does not make it fresh.

Configured 2FG fake/Isaac backends use explicitly declared internal contact
maps and report `SOURCE_DECLARATIVE`. These are geometry-derived spans, not
device measurements. See [mounted-finger configuration](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_description/doc/tool_configuration.md).

The default conventional action commands external aperture. Configured 2FG
assemblies also provide an explicit internal-grip action. Contact-span telemetry
alone does not enable internal gripping.

## Diagnostics

`onrobot_gripper_controllers/GripperStateBroadcaster` also publishes a standard
`diagnostic_msgs/msg/DiagnosticArray`. For a standalone launch the topic is
`/diagnostics`; a namespaced gripper gets its own `/<namespace>/diagnostics`
stream, and the broadcaster's `diagnostics_topic` parameter can select another
remappable name.

The array contains connection, fault, safety, freshness, and health-counter
keys plus the available device readings for the selected model. Some value
names include their units, for
example `diagnostic_external_width_mm`,
`diagnostic_realtime_linear_velocity`, or `diagnostic_temperature`. Missing or
unsupported measurements are omitted from the diagnostic array and are
represented by validity flags in `GripperState`; a numeric placeholder must not
be treated as zero.

For 2FG7, 2FG14, RG2 and RG6, `GripperState.firmware` contains the version read
from the connected gripper, including the source hash when the device supplies
one. Unknown or invalid identity is an empty string, not a configured version.
Diagnostics use `firmware: unknown` in that case. A configured `firmware` label
is reported separately as `configured_firmware`. Connection identity is
refreshed after reconnect; it does not imply the motion sample is fresh.

With bringup running, inspect state and diagnostics without opening another
connection to the gripper:

```bash
ros2 topic echo --once --qos-reliability best_effort /gripper_state_broadcaster/state
ros2 topic echo --once /diagnostics
```

Prefix both topics with the gripper namespace when using multiple instances.
The diagnostic `firmware_source` key distinguishes `device-connection` from
`unavailable`. Board revision, CRC and source-hash fields are provided only by
2FG devices; RG supplies product code and numeric firmware version. 3FG
firmware identity remains unavailable. These fields are not device serial
numbers. Cached diagnostic values may still be present with increasing age;
check `diagnostic_age` and the status level before using them.

### Force values and signs

The 2FG force values preserve the device's signed measurements in Newtons:
closing into an object is negative and opening into an object is positive.
Positive force targets still request a closing grip. An application that wants
a positive display magnitude must negate a valid closing feedback value; it
must not change the command sign.

RG2-FT reports a closing-force estimate from the usable fingertips in
`GripperState.force`. Compression is positive. If neither fingertip supplies
a usable wrench, `force_valid` is false. See the
[RG2-FT control guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md#control-the-gripper).

RG2 and RG6 report the force command in `diagnostic_command_force`, not a
force measurement. Likewise, 3FG `diagnostic_force_percent` reports
the last force target in percent, not measured contact force.
`diagnostic_force_provenance` is `2` (`CommandDerived`) for these values.
The separate 3FG force-grip and grip-lost flags are available in diagnostics
and in `ThreeFingerState`.
The ordinary grip-detected flag can also indicate obstructed movement, including
contact between the fingers, and does not independently confirm an object.

### Task opening and physical joint state

`GripperState.task_aperture` is the external opening in metres. It is also the
external diameter for 3FG. `physical_joint_name`, `physical_position` and
`physical_velocity` describe the primary URDF finger joint from the same
hardware sample. Check each validity flag. The physical units are metres for
2FG finger travel and radians for RG/3FG finger rotation. These fields are
separate from raw mechanism measurements and from commands.

## Conventional 3FG commands

`ThreeFingerCommand` is an action for Move or Grip using an external or internal
diameter in metres and a force setting in percent. `ThreeFingerState` reports
both contact diameters, their limits, device status and controller readiness.
The force percentage is a command-derived setting. It is not measured force.
See the [controller guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_controllers/README.md#three-finger-conventional-control)
for examples, result meanings and Stop behavior.

## RG2-FT IMU

`Rg2FtImuState` reports device tilt, native acceleration including gravity,
response age and usability from the RG2-FT motion session. Its header is
publication time; `received_time` estimates host response time from steady age,
not sensor acquisition time. The quaternion uses w/x/y/z order. Its axes differ
from native acceleration axes, so the message has no shared TF frame. The
current device does not measure yaw. See the
[RG2-FT guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md#show-imu-tilt-in-rviz) for the optional
relative pose display.

For the Isaac backend, `received_time` is the simulation acquisition time and
`yaw_observed` remains false. The separate standard `sensor_msgs/Imu` topic uses
`imu_link` axes for every field. See the
[simulated IMU guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#simulated-rg2-ft-imu).

## Vacuum channels

`VacuumCommand` requests Grip, Idle or Release on channel A, B or both.
These interfaces are for VG10/VGC10.
`VacuumState` reports measured vacuum percentages, electrical values, temperature,
pump speed, connection state and command/recovery acknowledgements. Vacuum is
not force or seal detection. See the
[vacuum interface guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/doc/VACUUM_CONTROL.md#commands-and-feedback).

VGP20 uses separate `Vgp20Command` and `Vgp20State` interfaces for four channels.
It provides Grip and Release, reported grip/release status and pump current,
not Idle or pump speed. Do not reuse `VacuumCommand` channel numbers: VGP20
channel 2 means C, not both channels. See
[VGP20 commands and state](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/doc/VGP20_CONTROL.md#commands-and-state).
