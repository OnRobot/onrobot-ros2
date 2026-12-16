# OnRobot HEX-E and HEX-H description

View the HEX-QC v3 sensor in RViz or mount it between a robot and a tool.
Both variants have the same exterior. The model includes backplate A on the
robot side and the open Quick Changer socket built into the sensor. Do not
stack another robot-side Quick Changer on that socket.

The URDF uses slightly larger, simpler meshes for path planning. They enclose
the detailed CAD surfaces and extend up to 1.5 mm beyond them. Use the detailed
model to check the mounting fit.

## View the model

Build `onrobot_hex` and `onrobot_gripper_demos` in a ROS 2 Jazzy workspace and
source its install setup. The description alone does not require RViz or the SDK.

```bash
ros2 launch onrobot_gripper_demos hex_display.launch.py
ros2 launch onrobot_gripper_demos hex_display.launch.py variant:=H quick_changer:=complete prefix:=left_
```

Enable **Mounting and sensing frames** in RViz to see the axes. Use
`start_rviz:=false` to start only the state publisher. Use distinct
`namespace` and `prefix` values for multiple sensors. A separate RViz process
must subscribe to the TF topics in the same namespace.

| `quick_changer` | What you can attach at `hex_tool` | Distance from the robot flange |
|---|---|---|
| `none` (default) or `receiver` | A tool with its own mating QC half. Both options show the same open socket. | 50 mm |
| `complete` | A plain payload. The model adds the mating tool plate. | 67.4 mm |

## Mount a gripper

To try a moving 2FG7 in RViz, use the [mounting demo](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/README.md#mounting-demo)
with `mount:=hex`.

In the Xacro example below, the HEX socket replaces the robot-side half of the 2FG7
Quick Changer. The gripper keeps its tool-side half. The translation aligns the
two mating faces. The rotation lines up the locking pin and connector.

```xml
<xacro:include filename="$(find onrobot_hex)/urdf/onrobot_hex_macro.xacro"/>
<xacro:include filename="$(find onrobot_2fg7)/urdf/onrobot_2fg7_realmesh_macro.xacro"/>
<xacro:onrobot_hex parent="wrist_flange" prefix="sensor_"/>
<xacro:onrobot_2fg7_realmesh parent="sensor_hex_tool" prefix="tool_"
    robot_side_qc="false" include_ros2_control="false"
    origin_xyz="0 0 -0.0137" origin_rpy="0 0 ${pi}"/>
```

Use a parent link that already exists. The example adds geometry only.
For a different gripper, check which parts it includes and where its mount
frame sits. Do not reuse the 2FG7 offset without checking. If your tool has
no QC half, select `complete` and attach its mating face to `hex_tool` with
a fixed joint. Macro translations use metres and rotations use radians.

## Sensing frame and mass

`hex_sensing` is at the center of the black band, 21.5 mm from the robot
flange. Its +Z axis points toward the tool and -Y points toward the body
connector. These are model axes. The direction and sign of each measured
force and torque have not been verified against them. The
`onrobot_hex_sensor` collector publishes in the device frame. Once you have
verified the transform, enable **Device wrench** in RViz and select the
collector's wrench topic.

The stock mass is 0.347 kg for HEX-E and 0.350 kg for HEX-H, including the
built-in socket and backplate. For `complete`, use `qc_mass_kg` to supply the
mass of the extra tool plate if you know it. Its default contribution is zero.
The center of mass and inertia are estimates based on the CAD volumes.
The description does not simulate sensor compliance or produce wrench data.
