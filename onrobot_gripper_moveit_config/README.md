# OnRobot gripper MoveIt 2 configuration

Plan and execute gripper opening changes with MoveIt 2. The planning group uses
the physical finger joint, so the fingers and their collision geometry move
with the planned state. A dedicated action adapter converts the physical target
to the task aperture consumed by the existing OnRobot controller.

## Try a gripper without hardware

After building and sourcing the workspace, run:

```bash
ros2 launch onrobot_gripper_moveit_config moveit_gripper.launch.py \
  model:=2fg7 backend:=fake
```

In another sourced terminal, send one planned physical-joint target:

```bash
ros2 run onrobot_gripper_moveit_config moveit_gripper_smoke \
  --ros-args -p joint:=finger_stroke -p target:=0.010
```

For RG2 or RG6, select that model in the launch command and use
`-p joint:=finger_joint -p target:=0.3` in the second command. For 2FG14,
the same 0.010 m physical-joint example applies. `namespace` is optional; when
set, also give the smoke command `-r __ns:=/your_namespace`.

For a real gripper use `backend:=real host:=<gripper-IP> port:=502`. Ensure the
installed fingers match the stock description and the motion area is clear.
Do not run a separate showcase or another device owner at the same time.

## Three-finger unloaded positioning

3FG15 and 3FG25 are available for evaluation with the real, fake and Isaac backends.
Plan `finger_angle` in radians; the two other fingers are mimic joints. For
example, start a fake 3FG25 with its stock silicone tips and position-3 mounting:

```bash
ros2 launch onrobot_gripper_moveit_config moveit_gripper.launch.py \
  model:=3fg25 backend:=fake fingertip_position:=3 fingertip_material:=silicone
ros2 run onrobot_gripper_moveit_config moveit_gripper_smoke \
  --ros-args -p joint:=finger_angle -p target:=1.0
```

Run the second command in another sourced terminal. For the default 3FG15,
use `model:=3fg15 fingertip_position:=2 fingertip_material:=13_silicone`.
All stock tip/mount selections use the shared
[three-finger configuration catalog](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_description/doc/tool_configuration.md#three-finger-stock-configurations).
The same selection determines the planner geometry and backend configuration.
Real launches default to `configuration_mismatch_policy:=reject`, so a settings
mismatch blocks control without changing device settings. Confirm the fitted
hardware and provide the device connection parameters before using real control.

The physical action remains `ParallelGripperCommand` at
`physical_gripper_controller/gripper_cmd`. The adapter sends only
`ThreeFingerCommand` **Move** to `diameter_controller/command`.
`grip_direction:=external` selects the diameter between inner tip faces;
`grip_direction:=internal` explicitly selects the outer-tip diameter. Internal
selection changes only this Move coordinate. It does not request a Grip operation.
Native mechanism angle, visual `finger_angle`, tip diameter and task diameter
are distinct. Diameter is not finger travel.

Execution requires advancing, matching `ThreeFingerState` and `GripperState`
feedback, valid calibration and active control. Changed publishers during a
motion, changed limits, invalid state and stale samples cancel the action.
An unconfirmed stop inhibits later motion until the adapter is restarted after
the downstream condition has been resolved. A `GRIPPED` or `OBSTRUCTED` result
cannot complete a Move successfully. Terminal state must be fresh and settled.

The shared 3FG launch runs the controller manager at 100 Hz and publishes generic
state on every update. Typed state uses an independent 50 Hz timer. Keep the
generic broadcaster on every controller update with `publish_rate` at least the
controller-manager rate; the shared launch rejects lower rates. A custom producer
that skips acquisitions can prevent matching feedback and cause goal rejection
or cancellation, even when each topic separately appears fresh.

The position result preserves measured physical position. The conventional Move
completion tolerance is 3 mm in diameter, separate from the tighter check that
measured angle and diameter agree. A real endpoint can differ from its target
by 1-3 mm; neither command targets nor measured physical feedback are silently
clamped to hide that difference. A target outside live diameter limits is rejected,
including an ideal CAD endpoint outside the device's quantized range.

Keep velocity and effort arrays empty. Move has no adjustable cruise speed,
and force percentage is not measured force or joint torque. This path provides
unloaded positioning; loaded Grip and realtime control are not supported.
For `backend:=isaac`, first start the [3FG Isaac bridge](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#3fg15-and-3fg25-unloaded-motion)
with matching stock fingers.

## Coordinates and stock limits

The public task-aperture action remains `/gripper_controller/gripper_cmd`, in
metres. MoveIt instead sends the same standard
`control_msgs/action/ParallelGripperCommand` type to
`/physical_gripper_controller/gripper_cmd`, using the physical joint below.
These action endpoints are deliberately distinct: their positions have different
meanings and, for RG grippers, different units.

For configured 2FG internal gripping, add `grip_direction:=internal` and a matching
assembly selection, for example `mounting:=inward fingertip:=standard_silicone`.
MoveIt still plans the physical finger joint; the adapter converts its target to
the outer contact span and forwards it to `internal_gripper_controller/gripper_cmd`.
Fresh, consistent contact-span feedback is required. See
[finger configuration and internal gripping](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_description/doc/tool_configuration.md)
for configuration requirements and the separate action coordinate.

| Model | Physical planning joint | Unit | Stock planning aperture |
| --- | --- | --- | --- |
| 2FG7 | `finger_stroke` | m, one-jaw travel | 33-71 mm |
| 2FG14 | `finger_stroke` | m, one-jaw travel | 55-105 mm |
| RG2 | `finger_joint` | rad, CAD linkage angle | 0-101.1 mm |
| RG6 | `finger_joint` | rad, CAD linkage angle | 0-150 mm |

These ranges describe the supplied geometry. Other finger configurations may
have different limits. Changing fingertip orientation or geometry requires a matching
description and profile. The adapter also checks live device limits; it does
not stretch the geometry to fit a different aperture range. CAD joint zero on
RG grippers is below rubber contact, so the supplied profile has a nonzero
minimum planning angle.

The leader is the group's only active joint. Include the supplied follower
joints in the group as URDF mimics so copying a planned state updates the whole
linkage. Do not add the `grip_stroke` GPIO resource or the raw mechanism
measurement as independently planned actuators.

## Execution and safety behavior

For parallel grippers, the adapter uses the installed, hashed geometry profile and requires
fresh joint, typed gripper-state and task-limit feedback. Inconsistent geometry,
stale state, faults and out-of-range targets prevent execution. Small measured
pad compression or encoder quantization at a boundary may be represented at
the rigid geometry endpoint; this never changes the original measured topics
or permits an out-of-range command.

A new goal cancels the preceding goal and waits for its final response before
forwarding another. Lost state cancels an active goal. If cancellation cannot be
confirmed, further motion is blocked; inspect the device and restart the
adapter only after the condition is resolved. This software mechanism is not a
safety-rated stop.

The adapter currently accepts position-only goals. Leave the optional velocity
and effort arrays empty. It rejects those fields rather than interpreting an
angular effort as a gripping force. Planning velocity/acceleration limits affect
the planned trajectory, but this gripper action executes its final target; they
are not a command to track each timed trajectory point or a hardware speed limit.
Use the documented conventional/realtime interfaces for explicit device control.

The parallel-gripper conventional controller can report a grasp stall as success. The adapter
preserves that distinction: a grasp stall does not mean the requested physical
position was reached, and it does not establish force accuracy.

Parallel-gripper position completion uses the conventional controller's aperture tolerance
(1 mm by default). The result contains the measured physical position, which
can differ slightly from the target. The standalone launch reads this tolerance
from the controller configuration. For a custom integration, set the adapter's
`task_goal_tolerance_m` to match the controller's `goal_tolerance`, in metres.
The separate `joint_agreement_tolerance` checks that measured aperture and
physical-joint feedback describe the same position.

The adapter cancels an unfinished action after 20 seconds by default
(`goal_timeout_s`). The standalone launch gives this gripper action extra time
in MoveIt so force-dependent motion is not canceled at the planned trajectory's
arrival time. State-loss cancellation and explicit cancellation remain active.

## Add to an application

For an arm with a 2FG7, 2FG14, RG2, RG6 or RG2-FT, pass
`group_qc_collisions:=true` when expanding the gripper Xacro **for MoveIt**.
The planner then checks the same triangles in fewer collision shapes. The
robot-side Quick Changer remains removable. The standalone MoveIt launch
already selects this option for the 2FG and RG models it supports.
Set `group_qc_collisions:=false` to use the original pieces in MoveIt.
If you use custom link padding or mesh scaling, check clearance with your settings.
Leave the option off for physics simulation to keep the separate convex pieces.

Include normal OnRobot bringup, this adapter and its matching profile. Configure
MoveIt's native `ParallelGripperCommand` controller handle using
`config/moveit_controllers.yaml`, selecting the correct physical joint. Preserve
the relative action/topic names when using a ROS namespace. For custom prefixed
descriptions, the adapter's `joint_prefix` parameter must match all joint names.

The supplied SRDF excludes contact between assembled mechanical neighbors and
RG mating pads at the closed endpoint. All collision-bearing links, including
the fingertips, still collide with planning-scene objects. These exclusions do
not change the Isaac asset's contact physics. Recheck the collision matrix and
coordinate profile whenever replacing fingers or collision meshes.

The standalone launch supports real and fake backends for all listed models.
The Isaac backend is available for 3FG15/3FG25 unloaded Move.
