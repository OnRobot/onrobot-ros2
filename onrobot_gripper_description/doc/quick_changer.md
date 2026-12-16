# Quick Changer assemblies

The default 2FG7, 2FG14, RG2, RG6 and RG2-FT models include both Quick Changer halves. Set
`robot_side_qc:=false` to remove the robot-side half while leaving the tool-side
half on the gripper. This selects geometry and mass properties, not a command to
release a physical tool.

In a built and sourced ROS workspace:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=fake control:=conventional robot_side_qc:=false
```

Omit the argument, or set it to `true`, for the normal assembled model. The
choice applies to both detailed and simple geometry. Finger choices, control
interfaces, limits and existing frame poses are unchanged.

For RG2 and RG6, the same argument is available in their model control launches
and in the shared showcase. It keeps each model's finger, extension, control
and display settings unchanged.

## Attach the tool to another mount

The fixed frame `tool_side_qc_mount` marks the mating plane. Its axes match
`base_link`. With a prefix, the frame receives the same prefix.

| Model | Mating plane along `base_link` +Z |
|---|---|
| 2FG7 | 13.7 mm, including the 0.1 mm mesh origin offset |
| 2FG14 | 13.6 mm |
| RG2 | 13.64 mm |
| RG6 | 13.6 mm |
| RG2-FT | 13.64 mm |

To compose a tool-only gripper with a mount, align the mating frame with the
mount's output frame. Use the model macro's `robot_side_qc="false"`, `parent`,
`origin_xyz` and `origin_rpy` parameters. Each macro instance has its own
Quick Changer selection.

## Dual Quick Changer and angle brackets

Include `onrobot_gripper_description/urdf/mounting_accessory.xacro` in your
robot description. Attach the accessory to your robot flange with the
`onrobot_mounting_accessory` macro. For example:

```xml
<xacro:onrobot_mounting_accessory parent="tool0" prefix="qc_" kind="dual"/>
```

| `kind` | Output frames with `prefix="qc_"` | What to attach |
|---|---|---|
| `dual` | `qc_left`, `qc_right` | One tool-side half per socket. Both receivers are already on the changer. |
| `bracket45`, `bracket90` | `qc_flange` | The normal robot-side receiver, then the tool. Only the outward mounting face is modeled. |

The example uses a 2FG7 on each occupied port. On the Dual Quick Changer,
the two port axes are 120° apart. Each 2FG7 keeps its tool-side half. On
either bracket, the 2FG7 keeps both halves. See
[the mounting demo](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/README.md#mounting-demo) for launch commands.
The Dual Quick Changer weighs 416 g on average. The bracket masses are estimates:
207 g for 45° and 181 g for 90°. The model does not include mounting bolts for the brackets.

## Mass properties

The normal assembly retains its existing mass, center of mass and inertia.
The tool-only model subtracts the measured 66.2 g robot-side half. Its center of
mass and inertia use a provisional uniform-cylinder estimate for that removed
part. The standard 2FG7 total is 1.148 kg with the robot-side half and 1.0818 kg
without it. The corresponding 2FG14 totals are 1.543504 kg and 1.477304 kg.
The standard RG2 totals are 0.875575 kg and 0.809375 kg. Its base link changes
from 0.263 kg to 0.1968 kg.

The standard RG6 totals are 1.384 kg and 1.3178 kg. Its base link changes
from about 0.494165 kg to 0.427965 kg.

The RG2-FT totals are approximately 0.954351 kg and 0.888151 kg. Its base
link changes from 0.263 kg to 0.1968 kg. Both selections use the same fingertip
sensor and IMU frames.

The removed part's visuals and collisions are omitted together. The tool-side
housing remains, including collision pieces that leave its mating recess open.
