# OnRobot RG2 ROS 2 description

URDF/Xacro, meshes, and model-specific control configuration for
the OnRobot RG2. Use the workspace Getting Started guide for installation and
starting the driver.

## Configure the description

Available Xacro options are:

- `fingertip_orientation:=inwards|outwards`
- `fingertip_material:=standard|x|50_standard|50_x|100_standard|100_x`
- `robot_side_qc:=true|false`, as described in the
  [Quick Changer assembly guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_description/doc/quick_changer.md)

The package contains simplified and detailed mesh Xacros. The installed
control launch uses the detailed model.

## View the geometry

Start RViz and a joint slider without connecting to a gripper:

```bash
ros2 launch onrobot_gripper_demos rg2_display.launch.py
```

The slider moves the physical joint within the selected fingers' travel limits.
It starts halfway open. Select another assembly with the same `fingertip`,
`extension` and `tool_configuration` options used by the control launch:

```bash
ros2 launch onrobot_gripper_demos rg2_display.launch.py fingertip:=x_rubber extension:=50mm
```

Use `gui:=false` for a fixed pose, `joint_position` for an initial angle in
radians, and `start_rviz:=false` to publish only the description and joint state.
`namespace` separates ROS topics and `prefix` separates link and joint names.

## Control

Use the shared launch file for fake or physical control:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2 backend:=fake start_rviz:=true
```

Set `backend:=real`, `host`, and `port` for a physical gripper. The conventional
RG state reports measured aperture but not measured gripping force, so
`/joint_states` omits effort and the conventional panel shows aperture only.
The configured force limit is still sent with each motion command.

Set `control:=realtime` to control aperture position or mechanism angular
velocity. Aperture includes the configured fingertip offset. The realtime RViz layout provides
Open, Close, target, force-limit, and held-velocity controls.

For Isaac Sim setup, motion tests and hardware shadowing, see the
[Isaac integration guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md).

The fingertips contain Gazebo contact parameters. These are simulation inputs,
not guaranteed gripping-performance values; check and adjust them for your payload, surface condition, and simulator.
