# OnRobot VG10 geometry viewer

Inspect a VG10 with four manually positioned arms and selected vacuum cups.
This package provides evaluation geometry, rigid collision meshes and cup frames.
It does not connect to hardware or simulate vacuum, seals, cup deformation,
holding force or payload capacity.

For real channel commands and measured vacuum, see the separate
[vacuum control guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/doc/VACUUM_CONTROL.md).
The geometry viewer below remains independent of hardware.

## View a configuration

Build and source your Jazzy workspace, then run:

```bash
ros2 launch onrobot_gripper_demos vg10_display.launch.py
ros2 launch onrobot_gripper_demos vg10_display.launch.py a1_deg:=90 a2_deg:=135 b1_deg:=180 b2_deg:=270
ros2 launch onrobot_gripper_demos vg10_display.launch.py layout:=eight_40
```

Each arm angle is in degrees, from 0 through 270 inclusive. `auto` uses the
layout's initial angle. Zero is the supplied folded CAD pose. Positive angles
rotate about the arm frame's negative Z axis, opening outwards first. All four
joints are passive revolute joints. Joint state publisher initializes their
positions through its ordinary `zeros` parameters; robot state publisher
publishes the resulting transforms. Joint states and TF use radians. The viewer
has no actuation sliders or ros2_control interfaces.

| Layout | Selected ports | Cup size | Initial arm angles |
|---|---|---|---|
| `sixteen_30` (default) | All 16 | 30 mm | 0 degrees |
| `sixteen_15` | All 16 | 15 mm | 0 degrees |
| `eight_40` | Outer and inner port of each arm | 40 mm | 135 degrees |
| `four_30_body` | 13-16 | 30 mm | 0 degrees |

Unused ports have blind plugs. `cup_size_mm:=15`, `30` or `40` checks a named
layout's size; it does not resize the model. Use a custom file for other cup
selections. Adjacent arm ports are 35 mm apart, so adjacent 40 mm cups overlap.
Named layouts use separated cups at their default angles. Check clearances
again after changing angles or cup selections.

Use `start_rviz:=false` for an existing viewer. For multiple instances, set a
unique namespace and frame prefix:

```bash
ros2 launch onrobot_gripper_demos vg10_display.launch.py namespace:=left_tool prefix:=left_
```

Topics, including `tf` and `tf_static`, are relative to the namespace. An external
RViz instance needs the same namespace or matching remappings. Its fixed frame
in this example is `left_vg10_mount`.

## Arms, ports and channels

The diagram shows the X/Y coordinates of the folded tool. +Z points towards the cups.
The arrows show the folded arm directions; numbers are model port identifiers,
not markings on the physical tool. Each arm's ports run from its outer end to
its hinge. Channel A serves the +Y hinges and body ports; channel B serves the -Y
hinges and body ports. Cups keep their channel assignment as the arms rotate.

```text
                           +Y (channel A)

        a1 hinge (-X,+Y)          <--- a2 hinge (+X,+Y)
            |
            v
                        13     14
                        15     16
                                           ^
                                           |
        b1 hinge (-X,-Y) --->          b2 hinge (+X,-Y)

                           -Y (channel B)          +X ->
```

| Host link | Ports, outer to inner | Hinge XYZ in `vg10_body` (m) | Zero yaw |
|---|---|---|---|
| `vg10_a1` | 1, 2, 3 | -0.0525, +0.0525, 0.09239446181646 | +90 degrees |
| `vg10_a2` | 4, 5, 6 | +0.0525, +0.0525, 0.09239446181646 | 0 degrees |
| `vg10_b1` | 7, 8, 9 | -0.0525, -0.0525, 0.09239446181646 | 180 degrees |
| `vg10_b2` | 10, 11, 12 | +0.0525, -0.0525, 0.09239446181646 | -90 degrees |
| `vg10_body` | 13, 14 (A); 15, 16 (B) | N/A | N/A |

N/A means the body ports do not belong to a revolute joint. The arm fitting
seats are at local X = -0.105, -0.070 and -0.035 m, Y = 0, Z = 0.0012 m.
Body seats are at X/Y = +/-0.0175 m and Z = 0.09365 m. The supplied CAD places
body cup contact planes 0.0555 mm below matching arm cup contact planes.

## Custom selections

Copy [custom_example.yaml](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_vg10/config/custom_example.yaml) into your application:

```bash
ros2 launch onrobot_gripper_demos vg10_display.launch.py layout:=custom configuration:=/absolute/path/custom.yaml
```

The input requires schema version 1, model `vg10`, units `length: m` and
`angle: deg`, all four `arm_angles_deg`, and 1-16 cups. Each cup has a unique
identifier `name`, an unused integer `port` from 1 through 16, and integer
`size_mm` 15, 30 or 40. Ports determine host links, channels and fitting poses.
Leave angle and size launch overrides at `auto` when using a custom file.
Unknown fields, duplicate keys or ports, malformed names, nonfinite values and
angles outside the range are rejected before publishers start.

Custom layouts are not certified collision-free. Arbitrary free cup poses,
hoses and mounting brackets belong in your robot's Xacro. The resolver supports
only the existing tool ports and does not invent pneumatic connections.

## Compose with a robot or another asset consumer

Resolve the configuration once:

```bash
python3 -m onrobot_gripper_description.vg10_configuration \
  --layout sixteen_30 --a1-deg 90 --output /absolute/path/vg10-resolved.yaml
```

Include the macro and name an existing parent link:

```xml
<xacro:include filename="$(find onrobot_vg10)/urdf/onrobot_vg10_macro.xacro"/>
<xacro:onrobot_vg10 configuration="/absolute/path/vg10-resolved.yaml"
                   prefix="tool_" parent="tool_flange"
                   origin_xyz="0 0 0" origin_rpy="0 0 0"/>
```

The macro preserves joint zero origins and limits. Your robot's joint state
publisher must supply the desired arm positions in radians; a URDF alone does
not set initial joint positions. The standalone viewer supplies the resolved
`initial_position_rad` values. Prefixes apply to every link and joint.

Use `--format json` for JSON or `--format urdf` for an expanded standalone URDF.
Use `--layout custom --configuration /absolute/path/custom.yaml` for a custom
file. Regenerate resolved files after changing input or installed assets.

The resolved schema contains five rigid `links`, each with `parts` and `inertial`,
four `joints`, and `cups` with an explicit host `link` and channel. Component
identities and mesh URIs are reused across instances. Part and cup XYZ/RPY and
link inertias are relative to their owning link. Joint XYZ/RPY describes the
parent-to-child transform at zero; rotate about `axis` by `initial_position_rad`
after that transform. The top-level `inertial` describes the complete assembly
at those initial positions. Resolved lengths, angles and masses use metres,
radians and kilograms. The installed [resolved schema](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_vg10/config/resolved.schema.json)
defines the JSON shape. Runtime use needs no CAD tools or NumPy.

## Frames and evaluation mass

`vg10_mount` preserves the CAD assembly datum and coincides with `vg10_body`.
CAD X maps to ROS X, CAD Z to ROS Y, and CAD negative Y to ROS +Z. Both Quick
Changer halves and the supplied cable holder are included. Verify the mating
flange transform for your robot before using the model for placement.

Every cup has `vg10_<name>_mount` at its fitting seat and
`vg10_<name>_contact` at its uncompressed lip plane. Both have +Z pointing away
from the tool. These frames describe geometry and do not report contact or seals.

The standard sixteen-30-mm-cup assembly provisionally weighs 1.754 kg: the
1.62 kg datasheet tool mass plus a 0.134 kg Quick Changer. This assumes the
1.62 kg includes the standard cups and excludes the Quick Changer; that scope
is unconfirmed. Arm and attachment masses use estimated densities and CAD solid
volumes. The fixed body receives the residual tool mass. Each rigid link has a
full positive inertia tensor; fixed cup frames are massless. Other cup selections
change the estimated assembly mass. Do not add the Quick Changer mass again.
Hoses and custom supports are excluded.

Joint friction is 6 Nm, the datasheet's typical manual holding torque. The URDF
velocity limit of 1 rad/s is a preview bound, not motor performance. The effort
limit is zero because no actuator is modeled. The description supplies no drive
or guarantee that a simulator will implement Coulomb friction from URDF dynamics.

Visual DAE meshes include the body logos and cup materials. RViz shows the cups
as pale, opaque approximations. The logo has no collision geometry.
