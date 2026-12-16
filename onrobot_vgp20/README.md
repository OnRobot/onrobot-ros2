# OnRobot VGP20 description

View the VGP20 with its stock 16-cup layout and compose it into a robot URDF.
This description is for evaluation. It does not connect to a gripper or simulate
vacuum, cup compression or a retained payload.

## View the model

Build this package and `onrobot_gripper_demos` in a ROS 2 Jazzy workspace,
source the install setup, then run:

```bash
ros2 launch onrobot_gripper_demos vgp20_display.launch.py
```

The model includes both Quick Changer halves, 16 white 40 mm cups and the
standard fittings. The optional high-payload bracket is not included.
Use `include_robot_qc:=false` if your robot description already has the removable
robot-side half. This option removes that mesh without changing the mounting
datum. Use `prefix:=tool_` when adding more than one tool. `namespace:=tool`
separates the description and TF topics in the standalone viewer.
The description alone does not require RViz or the SDK.

## Mounting and cup frames

Include `urdf/onrobot_vgp20_macro.xacro` and call `xacro:onrobot_vgp20` with
`parent`, `prefix`, `origin_xyz` and `origin_rpy` as needed. Positions are in
metres and rotations are in radians. The origin places `vgp20_mount` at the
Quick Changer mounting datum. Its +Z direction points toward the cups.
For a macro call, quote string literals that look like booleans, such as
`prefix="'true'"`. Ordinary prefixes such as `tool_` need no extra quotes.

The cup grid is centred 36 mm along -Y from the mounting axis. There are four
cups per channel. The frames use the channel letters engraved on the body:

| Frame | Location |
|---|---|
| `vgp20_cup_mount` | Centre of the body's cup face, at Z = 76.6 mm |
| `vgp20_suction` | Centre of the uncompressed cup lips, at Z = 105.6 mm |
| `vgp20_channel_a` to `vgp20_channel_d` | Centre of each row at the cup lips |
| `vgp20_cup_a1_mount` to `vgp20_cup_d4_mount` | Individual fitting seats |
| `vgp20_cup_a1_contact` to `vgp20_cup_d4_contact` | Individual cup-lip centres |

Rows A-D run along decreasing Y. Cup numbers 1-4 run along increasing X.
These frames describe the stock assembly. They do not confirm that a cup has
sealed or that a selected channel holds an object.

## Mass and collision limits

`mass_kg` sets the **total mass of the displayed assembly**. Its default, 2.55 kg,
is the datasheet product mass. The included Quick Changer scope has not yet been
confirmed. Set this parameter to your measured assembly mass for dynamics work;
toggling `include_robot_qc` does not add or subtract an assumed accessory mass.
The centre of mass and inertia are uniform-density CAD estimates, not measured
properties. Hidden internal parts are not modelled individually.

All 16 cup positions reuse one hollow planning mesh. The spaces between cups
remain open. The URDF planning meshes enclose the detailed CAD surfaces and
extend up to 1.5 mm beyond them. This allowance is not a measured clearance
for the real tool. A simulator may use a different collision shape. Check its
shapes before using this description for contact tests. Suction attachment and
payload performance are not implemented or qualified by this package.
