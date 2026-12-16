# OnRobot gripper controllers

This package provides the model-neutral `ros2_control` controllers shared by
the supported OnRobot grippers. Applications normally start them through
`onrobot_gripper_bringup` rather than loading the plugins directly.

The package exports:

- `VacuumController`, with explicit channel commands, measured vacuum and recovery
  for VG10/VGC10. See the [vacuum guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/doc/VACUUM_CONTROL.md);
- `Vgp20Controller`, with separate four-channel Grip/Release commands and
  measured state. See [VGP20 control](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/doc/VGP20_CONTROL.md);

- `ThreeFingerCommandController`, which provides external/internal Move and Grip
  commands for the evaluation 3FG models;
- `ParallelGripperActionController`, which preserves the standard
  `control_msgs/action/ParallelGripperCommand` interface and issues an explicit
  device Stop when a goal is cancelled or preempted;
- `OnRobotRealtimeController`, which accepts semantic commands on
  `~/command`, publishes `~/state`, provides `~/stop`, and reports its command
  watchdog status;
- `GripperStateBroadcaster`, which publishes typed state on `~/state`,
  [contact spans](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_msgs/README.md#contact-spans) on
  `~/contact_spans`, and
  standard diagnostics on `/diagnostics` (or the namespace-resolved
  `diagnostics_topic` parameter); and
- `GripperRecoveryController`, which provides an explicit `~/recover` service
  without claiming a motion interface. On RG grippers it refuses recovery
  while either safety switch is pushed or a safety DC error is reported.

## Realtime commands and ownership

The conventional gripper action and the realtime controller claim the same
motion resources, so only one can be active. Realtime commands must be
refreshed before the configured timeout; otherwise the controller requests
Stop. Every motion mode remains a streaming interface, including position
targets. Motion messages need a nonzero `header.stamp` from the controller's
ROS clock and are checked for source freshness both when received and before
first application. A command received while inactive, or before activation,
cannot be reused after activation; the first active update is Stop. A
temporary failure to acquire the command lock is not treated as a timeout.
Once the controller receives Stop, it keeps that request separate from motion.
For a Stop between operations, follow the
[realtime Stop procedure](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/reference/messages.md#stop-before-starting-another-move).
Use one motion publisher; timestamps do not select which operator has control.

The supplied realtime model descriptions include the hardware state interface
`realtime_stop_ack_sequence` on the task joint. If you maintain a custom
`ros2_control` description, include that interface and use the matching
hardware plugin. This is a ROS interface, not a device register.

The standard launches select the hardware Stop checks automatically. If you
spawn the realtime controller yourself, set `rg_hardware_model` to `rg2` or
`rg6` for the corresponding physical gripper. For a physical RG2-FT, set
`rg2ft_hardware_stop_feedback` to `true` instead. Leave both settings at
their defaults for fake hardware and Isaac Sim.

## Conventional goals, cancellation and Stop

To interrupt conventional motion or return to idle after a goal finishes,
call `~/stop` (`std_srvs/srv/Trigger`) on the active conventional controller.
An interrupted goal reports **aborted**. A successful response means the
controller submitted Stop, not that the gripper is stationary. Check feedback
and physical standstill. The controller stays active and accepts a fresh goal.

RViz stamps each conventional goal when you send it. Use the same ROS clock
in your client and controller. The controller rejects future timestamps.
After Stop, it accepts only a newer timestamp. If simulation time is paused,
resume Play before sending a new goal.

If you use Stop and the clock runs backward or changes source in the same
session, restart the launch before sending another stamped goal. The same
timestamp could otherwise identify a goal sent before Stop. Switching
controllers does not start a new session. Older clients can leave
`command.header.stamp` at zero; the controller cannot tell when they sent
those goals. Use one motion owner.

The RViz target action refreshes its target until
measured completion or its bounded timeout. Each accepted conventional action
goal is a new command, even when its position and effort equal the previous
goal. Repeated updates within one goal are combined. Cancellation, deactivation
and controller switching request Stop and discard earlier motion commands,
so an unexecuted goal cannot run later. A replacement goal waits until the
hardware processes Stop. If cancellation cannot pass Stop to the hardware
immediately, the controller rejects cancellation, aborts the action and retries
Stop in its update loop. An accepted cancellation confirms the software handoff,
not that physical motion has already stopped; check device feedback.

Use a new UUID for every action goal, including repeated commands. Both the
parallel and three-finger controllers reject a reused UUID while ROS retains
the earlier goal handle. The rejected request does not send motion or replace
the earlier result.

The conventional controller requires the configured `max_effort_interface`
on its task GPIO resource. It waits for the backend to accept the command before reporting
completion. A rejected force or aperture request aborts the action and requests
Stop; `allow_stalling` does not turn rejection into a successful grasp. Correct
the request and send a new goal. Reported action effort is the requested target,
not a measured contact force.

If the control interface is busy, the controller retries sending the command for
up to two seconds after accepting the goal. This includes any wait for Stop when
replacing a previous goal. If it cannot send the command in time, it aborts the
action and requests Stop. Once sent, the backend has a separate two-second limit
to accept the command. Cancellation, replacement and invalid feedback discard
any command still waiting to be sent.

Set `validate_conventional_limits` to check external 2FG and RG goals before
replacing an active goal. The controller checks the requested aperture and
force against the current limits. During motion, it also checks that the
reported position is valid and the sample is at most 0.5 seconds old.
The conventional Isaac launch enables this option for these models.
The default is false.

If position or velocity feedback becomes invalid, the conventional action aborts
and requests Stop. This is not reported as a successful grip or stall, even with
`allow_stalling` enabled. After feedback is valid again, send a new goal to resume;
the interrupted target is not resumed automatically.
New goals use feedback from the last completed controller-manager update. If
that update is over 0.5 seconds old, the controller rejects new goals. It checks
current feedback again before sending motion.

Device communication, backend watchdog handling, and reconnect policy remain
in the hardware session. The realtime controller also stops a cached command
when its ROS source timestamp or steady receipt age exceeds
`command_timeout_ms`.

Configured 2FG assemblies can select the separate
`internal_gripper_controller/gripper_cmd` endpoint for conventional expansion
gripping. It uses internal span without changing the external action or joint
state. See [internal gripping](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_description/doc/tool_configuration.md#conventional-internal-gripping)
for setup, units, resource ownership and release behavior.

## Realtime 2FG force approaches

For 2FG7/2FG14, `FORCE_POSITION` uses a closing-force target and a
nonnegative approach-speed limit; `FORCE_VELOCITY` uses a closing-force
target and a signed approach velocity. The session checks the firmware and
model force range before admission. On 2FG7 firmware 1.0.34 or newer,
headless clients may also request zero or subminimum force: opening ignores
force, while closing uses at least 30 N. Zero force is not Stop; negative
force targets are rejected. Follow the [realtime panel instructions](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_rviz_plugins/README.md)
for grip, release and Stop; the typed state advertises backend availability.

## Diagnostics

The diagnostic status uses the standard `diagnostic_msgs/msg/DiagnosticArray`
shape. It contains one status for this broadcaster, with model/profile,
connection, freshness, safety, health-counter, and available device-telemetry
keys. `status.level` and `status.message` summarize health; consumers should
use the typed state validity flags before using an individual numeric value.
RG2 and RG6 report commanded force, not measured contact force. The 3FG
force key is a percentage. For the RG2-FT estimate and the 2FG sign
convention, see [force values and signs](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_msgs/README.md#force-values-and-signs).

The realtime controller publishes a separate status on `diagnostics` in its
namespace. Its status name is the controller's fully qualified node name
followed by `/command_watchdog`. The
default `diagnostic_rate` is 1 Hz, and `diagnostics_topic` can select another
nonempty topic. `controller_watchdog_stops` counts each expired cached command
once since configuration. `backend_watchdog_stops` reports the backend counter
from `~/state.watchdog_stops`; the two counts are independent. The
`last_watchdog_reason` key reports `source_timestamp_timeout` or
`steady_receipt_timeout`. This value is history, not an active hardware fault.
`controller_update_age_s` reports the steady-clock age of the latest controller
update. The status reports whether the controller is inactive, waiting for an
update or command, has a valid command cached, or is publishing stale update
data.

## Conventional aperture speed

The conventional action accepts task-aperture position and optional effort.
For 2FG7/2FG14, `command.velocity` is an optional maximum aperture speed, in
m/s. The controller selects the native speed using an estimated full-travel
peak at the requested force.

Supply one value greater than zero, with no NaN or infinity, or leave the array
empty to use `conventional_speed_percent`. A speed above the estimated peak
selects 100%. A speed below the estimated minimum selects 1%, with a warning
that the speed may exceed the request. Conversion uses the higher estimated
peak from opening and closing.
The force used for conversion is:

- `command.effort` when it is positive;
- `max_effort` when effort is omitted; or
- `default_force_n` when effort is explicitly zero.

The conversion requires current force limits and the connected device's
calibration. If these change before the command is sent, the goal is aborted.
RG/3FG and controllers without conventional-speed support reject nonempty
velocity arrays.

For example, the standard action message uses arrays, including for the
optional velocity field:

```bash
ros2 action send_goal /gripper_controller/gripper_cmd \
  control_msgs/action/ParallelGripperCommand \
  "{command: {name: [grip_stroke], position: [0.060], effort: [40.0], velocity: [0.080]}}"
```

The velocity value above is 0.080 m/s, not a native percentage.

## RG safety state and recovery

RG safety-switch status is published in the typed gripper state and in
`/diagnostics`. The `safety_status_valid` field distinguishes unavailable data
from an all-clear state. Once the physical switch is released and the work area
is clear, `~/recover` requests an explicit Stop/recovery transition. A safety
DC error requires a physical power cycle of the gripper. A successful service
response confirms that a request was queued,
not that hardware admitted or completed recovery. See the
[state and recovery guide](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/state-diagnostics-and-recovery.md) for the
result, inactive-call, and controller-reload behavior. ROS reporting is
supplementary and is not a safety-rated stopping function.

Before operating hardware, follow the workspace Getting Started guide for
safety, model support and recovery. Then use the interactive showcase:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2 host:=192.168.1.1 port:=502 \
  control:=realtime start_rviz:=true
```

## Three-finger conventional control

`ThreeFingerCommandController` provides conventional Move and Grip commands for
3FG15 and 3FG25. This remains evaluation support. Start it through the
[showcase](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/README.md). The controller is named
`diameter_controller` by default.

Choose **External grip** for the diameter between the inner edges of the
fingertips, or **Internal grip** for the diameter between their outer edges.
The ROS command uses metres. The RViz panel displays millimetres.
Force is a device setting in percent, from 1-100. It is not a force in newtons.

- **Move to target**, **Open / Maximum**, and **Close / Minimum** position the
  fingers without starting a force-grip operation.
- **Grip** uses the device's conventional grip operation in the selected direction.
- **Stop** interrupts the current operation. Action cancellation also requests Stop.
  The controller waits for device acknowledgement and fresh, settled feedback.

Changing the direction or force field does not send a command. The panel adjusts
its diameter range to the selected direction. Add `grip_direction:=internal` to
the showcase launch to start with Internal grip selected.

The action is `diameter_controller/command`, of type
`onrobot_gripper_msgs/action/ThreeFingerCommand`. For example, an external
Move to 80 mm with a 20 percent force setting:

```bash
ros2 action send_goal /diameter_controller/command \
  onrobot_gripper_msgs/action/ThreeFingerCommand \
  '{command: 0, grip_type: 0, diameter: 0.080, force_percent: 20.0}' --feedback
```

Set `command: 1` for Grip and `grip_type: 1` for Internal. Use a target within the
live limits for that direction. Stop is also available as a service:

```bash
ros2 service call /diameter_controller/stop std_srvs/srv/Trigger '{}'
ros2 topic echo /diameter_controller/state --once --qos-reliability best_effort
```

The state topic reports both diameters, their limits, calibration status, busy,
grip detected, force grip detected and grip lost. Its force percentage is the
last device setting, not measured contact force. `GripperState.task_aperture`
continues to report the external diameter; `/joint_states` contains physical
joints only.

The result distinguishes reaching a target from detecting a force grip. An
obstruction alone does not count as a successful force grip. Unavailable state,
invalid calibration or an out-of-range target prevents a new command. A failed
or canceled command is not resumed automatically. If Stop cannot be confirmed,
restore communication and request Stop again. If the hardware connection failed,
restart the launch. The interrupted command is not replayed after reconnecting.

Completion requires an acknowledged command and settled feedback. Defaults are
`goal_tolerance: 0.003` m, `settling_time: 0.15` s, `command_timeout: 8.0` s and
`state_timeout: 0.5` s. The position tolerance accommodates conventional device
settling; it is not a positioning-accuracy specification. These controller
parameters can be set in a custom controller YAML file.

Existing publishers on `diameter_controller/commands` can still send a
`std_msgs/msg/Float64MultiArray` containing one external diameter in metres.
This requests Move with `default_force_percent` (20 by default), regardless of
the panel's direction selection. Use the action when completion, a different
force setting, or internal gripping is needed. Only one command runs at a time.

The [3FG Isaac bridge](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#3fg15-and-3fg25-unloaded-motion)
supports unloaded Move in either direction. It reports `grip_supported: false`
and `force_percent_valid: false`; Grip is unavailable. After restoring simulation
feedback, use `recovery_controller/recover` before sending a new Move.

The fake backend uses approximate unloaded motion for Move and Grip. It never
reports contact or a force grip. A fake Grip that reaches its target returns
`TARGET_REACHED`, not `GRIPPED`. Loaded-grip behavior requires real hardware.
