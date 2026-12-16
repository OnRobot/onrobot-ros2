# OnRobot gripper hardware

This package connects OnRobot grippers to `ros2_control`. It exports hardware
plugins for physical devices, deterministic fake systems, and the simulation
adapters available in this repository.

Applications interact with standard command and state interfaces. The plugin
owns the ROS-independent tool API session and translates between:

- `grip_stroke`, the finger-dependent task aperture used by the standard
  parallel-gripper action, including commands from the MoveIt 2 adapter; and
- the model's physical mechanism coordinate used for feedback and
  visualization.

## Task opening and physical joints

Task opening is a `ros2_control` GPIO resource: `grip_stroke` for parallel
grippers and `grip_diameter` for three-finger grippers. GPIO here means a named
control resource; no electrical pin is involved. It keeps the opening coordinate
out of the URDF's physical joint tree. The physical joints are state-only.
Read opening from `gripper_state_broadcaster/state`; `/joint_states` contains
physical finger joints for RViz and MoveIt. Command names and units are unchanged.

When updating a custom description, move the task's command and state interface
declarations from `<joint>` to `<gpio>`. Remove the corresponding virtual joint
and empty link. Retain the physical joint declarations and all task limits,
Stop, recovery and validity interfaces. Update the messages, hardware plugins,
controllers and descriptions together. See the
[interface reference](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/reference/ros-interfaces.md#updating-existing-integrations).

The real 2FG plugin also accepts an existing custom task resource name. Its
physical `finger_stroke` resource is optional and may retain its unprefixed name.
For the supplied descriptions and other backends, keep the task and physical
resource names with the same instance prefix.

For RG grippers, task aperture includes the device's configured fingertip
offset. That setting must match the installed fingertips; changing the visual
model does not calibrate the device. The standard RG2 visual model follows
measured compensated aperture. Raw mechanism-angle feedback stays available
separately for custom-finger applications.

The real RG2-FT adapter uses its dedicated Tool API session profile. Its task
coordinate is the device-reported fingertip opening, without an extra host offset.
The physical CAD joint follows measured mechanism angle. See the
[RG2-FT guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md) for its supported modes and limits.

The standard RG Isaac backend also measures aperture between the inward-facing
rubber surfaces. Its available opening is limited by the USD joint travel.
Reducing the task range does not change the relationship between joint angle
and fingertip gap. Explicit assembly selections use their own contact map.
RG velocity commands slow down near the configured travel limits, then hold
the boundary position.

The fake RG backend uses the supplied inward-facing standard fingertip CAD
geometry. Zero aperture places the rubber surfaces in contact, and the
published aperture limits are bounded by that geometry and the selected joint
range. Custom fingertips require a matching geometry mapping.

## Communication and recovery

Communication runs in a session on a worker thread. The controller-manager
update loop exchanges commands and cached state with that thread, without
performing Modbus I/O. Connection faults remain visible through the gripper state and
diagnostics broadcasters until recovery succeeds.

Recovery controllers use protocol version 2 state interfaces declared in the
supplied Xacros. Update hardware, controllers and robot descriptions together.
Custom descriptions must also export the fields named in
`onrobot_gripper_msgs/fault_recovery_protocol.hpp`, alongside the existing
recovery command, acknowledgement and admission interfaces. Physical RG
backends require valid, clear safety feedback; kinematic simulation does not
invent physical switch state. Use synchronous hardware/controller updates.
See [state and recovery](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/state-diagnostics-and-recovery.md) for usage.

## Invalid and delayed feedback

Each physical read tries once to copy the session state without waiting for
its lock. If the session is publishing a sample at that instant, the adapter
keeps the last complete measurement. Its `sample_age` continues to increase.
Validity and sequence values change only when a newer complete sample is received.
During a transient invalid sample, the last finite physical finger pose may
remain visible in TF. The task position used by action controllers is never
replaced by a held visualization value. The joint-state filter omits unavailable
positions, preserving array alignment and the original timestamp. The
corresponding validity flags remain false, unavailable velocity/force values
remain unavailable, and a lifecycle reset or explicit device fault clears the
held pose.

## Command handling

The parallel-gripper plugins also expose a Stop command interface used
exclusively by the active motion controller. Cancelling or replacing a standard
gripper goal therefore interrupts the device command instead of only changing
the action status. A separate event identifies each new conventional goal,
even if its position and effort match the previous goal. The hardware,
fake and Isaac adapters process that event once; a canceled or deactivated
goal is cleared before it can be replayed.

Use the showcase package when you need the public launch interface with RViz:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=fake start_rviz:=true
```

See the workspace Getting Started guide for physical
hardware and the installed Isaac package documentation for
the available simulation backend.

## Fake motion

The 2FG7, 2FG14, RG2 and RG6 fake launches gradually accelerate and slow down
before reaching a position target. Conventional 2FG movement uses the selected
force and speed. RG position movement uses the force target and linkage angle,
so aperture speed changes as the fingers rotate. Realtime position and velocity
commands also move over time.

These are approximate unloaded motion models. Individual grippers can differ,
particularly during short moves and stopping. Force
feedback stays unavailable and grip detection stays false, even when a displayed
object lies between the fingers. Use Isaac Sim when contact or payload physics
are needed.

`fake_motion_mode:=auto` is the launch default. It selects unloaded motion for
2FG7, 2FG14, RG2, RG6 and RG2-FT with the default speed setting. To
select it explicitly, use `fake_motion_mode:=unloaded`.

Use `fake_motion_mode:=instant` for the earlier behavior: conventional targets
are reached immediately, and realtime motion uses constant speed without
acceleration or braking. It follows commands; it does not subscribe to real or
Isaac feedback. A positive `fake_motion_speed_m_s` selects a fixed conventional
speed with `auto` or `instant`; it cannot be combined with `unloaded`.
`fake_stall:=1` continues to prevent conventional movement for controller tests.
Stop holds the current pose immediately in every fake mode.

The 3FG15 and 3FG25 also support unloaded conventional fake motion, for evaluation.
Each uses external diameter and rotates the three fingers together according to
the selected standard fingertip mounting. The Move command has a fixed speed
profile, independent of the force percentage. Use `fake_motion_mode:=instant`
for immediate position changes. Fixed-speed and stall settings are only available
for the parallel grippers. See the [3FG15 guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_3fg15/README.md) or [3FG25 guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_3fg25/README.md).

## Conventional 3FG hardware

`OnRobotThreeFingerSystem` and `OnRobotThreeFingerFakeSystem` expose diameter,
force percentage, grip direction, Move/Grip selection and command/Stop
acknowledgements on the task GPIO. The real backend has one communication
worker. The control loop reads cached feedback and queues requests without
opening another device connection.

Physical finger angles remain on `/joint_states`. The generic task state stays
in external diameter; the dedicated controller publishes both diameter
coordinates. See [3FG conventional control](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_controllers/README.md#three-finger-conventional-control).
The ROS 3FG real backend uses Modbus TCP or RTU through the Tool API. Select
`transport:=rtu serial_device:=/dev/ttyUSB0 baud_rate:=1000000 slave_id:=65`
in the showcase launch for a serial connection. RTU uses even parity.

`OnRobotThreeFingerIsaacSystem` uses the same task GPIO and physical joints for
unloaded Move in Isaac Sim. It rejects Grip and reports force as unavailable.
Start the [3FG simulation bridge](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#3fg15-and-3fg25-unloaded-motion)
before launching ROS with `backend:=isaac`. Interrupted motion requires fresh
feedback and explicit recovery; it is never resumed automatically.

## Vacuum hardware

`OnRobotVacuumSystem` provides two vacuum channels on a logical GPIO resource.
One worker owns the Tool API connection. It publishes received device values
and latches communication faults without automatically releasing a payload.
See [vacuum control](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/doc/VACUUM_CONTROL.md) for
supported transports, commands and recovery.

`OnRobotVgp20System` provides a separate four-channel GPIO resource over TCP.
It uses the same single-worker and explicit-recovery pattern without changing
VG10/VGC10 interfaces. See [VGP20 control](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/doc/VGP20_CONTROL.md).
