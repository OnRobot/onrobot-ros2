# OnRobot 2FG14 ROS 2 description

URDF/Xacro, meshes, and model-specific control configuration for the OnRobot 2FG14.
Use the workspace Getting Started guide for installation and control bringup.

## Configure the description

The simplified and detailed descriptions default to outward fingertip
orientation. When composing a macro directly, select orientation per instance
with `fingertip_orientation:=outward|inward`; legacy `outwards|inwards` values
remain accepted. The standard inward assembly is available on fake and Isaac
backends through the model-neutral launch:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg14 backend:=fake mounting:=inward \
  fingertip:=standard_silicone start_rviz:=true
```

The inward preset uses a 4.98-54.98 mm task aperture interval over the 0-25 mm
physical finger stroke. The range is derived from the selected mesh contact
geometry; check the physical finger settings before using it on hardware.

The package includes `simplemesh_onrobot_2fg14.urdf.xacro` and
`realmesh_onrobot_2fg14.urdf.xacro`. Control bringup uses the detailed model by
default and accepts `description_xacro` when another installed variant is
needed. Configured assemblies use the detailed wrapper so the same checked
contact map is applied to the URDF and ros2_control limits.

## Control

Use the shared launch file for fake or physical control:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg14 backend:=fake start_rviz:=true
```

Set `backend:=real`, `host`, and `port` for a physical gripper. Add
`control:=realtime` to control aperture position and velocity. The realtime RViz layout provides Open, Close, target, and held
velocity controls.

The fingertips contain Gazebo contact parameters. These are simulation inputs,
not guaranteed gripping-performance values; check and adjust them for your payload, surface condition, and simulator.
