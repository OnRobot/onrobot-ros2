# OnRobot VGC10 geometry viewer

Compose a VGC10 with a selected vacuum cup layout and inspect it in RViz.
This package is for evaluation. It includes rigid CAD geometry, collision meshes
and fixed cup frames. It does not connect to a tool or simulate vacuum, sealing,
cup deformation, holding force or payload capacity.

For real channel commands and measured vacuum, see the separate
[vacuum control guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/doc/VACUUM_CONTROL.md).
The geometry viewer below remains independent of hardware.

## View a layout

Build and source your Jazzy workspace, then run one of these commands:

```bash
ros2 launch onrobot_gripper_demos vgc10_display.launch.py
ros2 launch onrobot_gripper_demos vgc10_display.launch.py layout:=single_40_extension
ros2 launch onrobot_gripper_demos vgc10_display.launch.py layout:=four_30_body
ros2 launch onrobot_gripper_demos vgc10_display.launch.py layout:=seven_15_adapter
```

The default is `three_40_adapter`. RViz shows the fixed assembly. There is no
actuation slider. Robot state publisher and joint state publisher run without
hardware or ros2_control interfaces. Use `start_rviz:=false` to publish the
model for an existing viewer.

| Layout | Cups | Mount | Default adapter angle |
|---|---|---|---|
| `single_40_extension` | One 40 mm cup and 50 mm extension | Adapter center | 90 degrees, channels joined |
| `three_40_adapter` | Three 40 mm cups | Adapter | 0 degrees, channels separated |
| `four_30_body` | Four 30 mm cups | Body | N/A |
| `seven_15_adapter` | Seven 15 mm cups | Adapter | 0 degrees, channels separated |

Here, N/A means that no adapter is fitted. Set `adapter_rotation_deg:=0` or
`adapter_rotation_deg:=90` to select either adapter orientation. The body layout
accepts only 0. At 90 degrees the channels are joined, so the cups cannot be
assigned to independent A and B circuits. Unused ports have visible blind plugs.
The adapter replaces the body's four threaded port inserts.

`cup_size_mm:=15`, `30` or `40` checks that the selected stock layout uses that
size; it does not resize geometry. Use a custom layout to change cup sizes.

For multiple viewers, set distinct namespaces and frame prefixes:

```bash
ros2 launch onrobot_gripper_demos vgc10_display.launch.py namespace:=left_tool prefix:=left_
```

Topics, including `tf` and `tf_static`, are relative to the namespace. An external
RViz instance must use the same namespace or matching remappings. The fixed
frame in this example is `left_vgc10_mount`.

## Custom cup layouts

Copy [custom_example.yaml](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_vgc10/config/custom_example.yaml) into your application,
edit it, and run:

```bash
ros2 launch onrobot_gripper_demos vgc10_display.launch.py layout:=custom configuration:=/absolute/path/custom.yaml
```

The file requires schema version 1, model `vgc10`, length unit `m` and angle
unit `rad`. Choose `mount: body` or `mount: adapter`, with adapter rotation 0
or 90 degrees. Provide 1-7 uniquely named cups. Each cup has integer `size_mm`
15, 30 or 40, and optional `extension_m` 0 or 0.05. Leave launch size and rotation
overrides at `auto` when using a custom file.

A `port` selects a fitting seat from [layouts.yaml](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_vgc10/config/layouts.yaml).
Names refer to the adapter at 0 degrees and rotate with it. Each port may be
used once. Its pose and channel are calculated together.

Alternatively, replace `port` with explicit fields such as:

```yaml
xyz_m: [0.08, 0.0, 0.12]
rpy_rad: [0.0, 0.3, 0.0]
channel: unknown
```

Positions must be within +/-1 m on each axis and angles within +/-2*pi radians.
These values locate the fitting seat in `vgc10_body`. Its local +Z points along
the cup, away from the fitting. `channel` must be `A`, `B`, `A+B` or `unknown`.
A joined adapter accepts only `A+B` or `unknown` for free poses. Free poses do
not remove a body or adapter plug and do not add a hose, bracket or pneumatic
connection. Their support geometry and mass belong to your application.
Check clearances and mounting feasibility yourself. Validation catches malformed
values, units, repeated ports and coincident fitting seats; it does not certify
custom geometry or detect every overlap.

## Compose with a robot

Resolve the layout once and save the resulting portable configuration:

```bash
python3 -m onrobot_gripper_description.vacuum_configuration \
  --layout three_40_adapter --output /absolute/path/vgc10-resolved.yaml
```

Include the macro from your robot Xacro and name a parent link that already
exists:

```xml
<xacro:include filename="$(find onrobot_vgc10)/urdf/onrobot_vgc10_macro.xacro"/>
<xacro:onrobot_vgc10 configuration="/absolute/path/vgc10-resolved.yaml"
                    prefix="tool_" parent="tool_flange"
                    origin_xyz="0 0 0" origin_rpy="0 0 0"/>
```

Regenerate the resolved file when your input layout or installed assets change.
It contains all component poses, cup frames, mesh URIs and mass properties.
Treat it as generated data; edit the input layout instead. Other asset consumers
can read the same snapshot without FreeCAD. Mesh URIs use the installed
`onrobot_vgc10` package and all mesh coordinates are in metres.

To write a standalone expanded URDF:

```bash
python3 -m onrobot_gripper_description.vacuum_configuration \
  --layout seven_15_adapter --prefix tool_ --format urdf --output /absolute/path/vgc10.urdf
```

Use `--layout custom --configuration /absolute/path/custom.yaml` for a custom
file. `--format json` writes the same resolved data as JSON.

## Frames and mass properties

`vgc10_mount` preserves the supplied CAD assembly origin. CAD X maps to ROS X,
CAD Z to ROS Y, and CAD negative Y to ROS +Z. Both Quick Changer halves and
the supplied cable holder are included. Verify the mating flange transform for
your robot before using the model for placement.
`vgc10_body` is fixed to the mount at zero offset.

Each cup has `vgc10_<name>_mount` at its fitting seat and
`vgc10_<name>_contact` at the uncompressed cup's lowest plane. Both frames have
+Z along the cup, away from the tool. Contact frame names describe geometry;
they do not report contact or a seal. Prefixes apply to all links and joints.

Mass properties are provisional evaluation estimates. The reference assembly
with three 40 mm cups assumes the datasheet's 0.814 kg includes those standard
attachments and excludes a 0.134 kg Quick Changer, giving 0.948 kg in total.
That mass scope has not been confirmed. Other layouts add or remove estimated
attachment masses. Component densities and CAD volume distributions provide
centers of mass and positive inertia tensors; they are not measurements.
All mass is aggregated into `vgc10_body`; fixed cup frames are massless. Do not
add the Quick Changer mass a second time. Hoses and custom supports are excluded.

The supplied STEP geometry provides the body, Quick Changer, adapter, extension,
fittings, plugs and cups. Visual DAE meshes include the body logos and cup
materials. RViz shows the cups as pale, opaque approximations. STL collision
meshes represent the rigid parts; the logo has no collision geometry. Fine threads,
silicone compliance and suction behavior are not physical simulation models.
