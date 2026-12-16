# Plan and execute with MoveIt 2

Use the [standalone MoveIt example](../onrobot_gripper_moveit_config/README.md#try-a-gripper-without-hardware)
to plan collision-aware motion without hardware, then select the real backend
after commissioning. The example uses these physical planning joints:

| Family | Planning joint | Unit |
|---|---|---|
| 2FG7, 2FG14 | `finger_stroke` | m, one-jaw travel |
| RG2, RG6 | `finger_joint` | rad, CAD linkage angle |
| 3FG15, 3FG25 (evaluation only) | `finger_angle` | rad, unloaded Move only |

For 2FG7, 2FG14, RG2 and RG6, `/physical_gripper_controller/gripper_cmd` maps
the physical target to `/gripper_controller/gripper_cmd` task aperture. Do not plan
the `grip_stroke` GPIO resource: it is the opening coordinate, not a physical joint.

When composing an application, include the supplied physical joint and follower
mimics, the matching profile and action adapter. Preserve the independent
task/physical endpoints and correct prefixes. See the
[integration instructions](../onrobot_gripper_moveit_config/README.md#add-to-an-application)
for controller configuration, supported fields and collision exclusions.

For 2FG7, 2FG14, RG2 and RG6 with Isaac, start the matching
[native controller bridge](../onrobot_gripper_isaac/README.md#parallel-gripper-conventional-control)
and launch MoveIt with `backend:=isaac isaac_controller:=conventional` and
external grip. For 3FG, use the [unloaded positioning guide](../onrobot_gripper_moveit_config/README.md#three-finger-unloaded-positioning).
The standalone MoveIt launcher has no RG2-FT profile; use the
[RG2-FT showcase](../onrobot_rg2ft/README.md#control-the-gripper) for that model.
Custom fingers require matching mapping and collision validation.
