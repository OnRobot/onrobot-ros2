# OnRobot 3FG25 ROS 2 description

URDF/Xacro, meshes, and conventional external/internal diameter control for the
OnRobot 3FG25. The ROS control is available for evaluation only.

To connect to a gripper and use the RViz controls, follow the
workspace Getting Started guide or run:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=3fg25 host:=192.168.1.1 port:=502
```

## Configure the description

Available Xacro options are:

- `fingertip_position:=1|2|3`
- `fingertip_material:=silicone|steel|knurled`

The package includes `simplemesh_onrobot_3fg25.urdf.xacro` and
`realmesh_onrobot_3fg25.urdf.xacro`.

## Diameter control

The panel selects external or internal grip, target diameter and force percentage.
See the [conventional 3FG control guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_controllers/README.md#three-finger-conventional-control)
for Move, Grip, Stop, feedback and action examples. Diameter uses metres in ROS
and millimetres in the panel.

The reference configuration uses fingertip position 3. The
`fingertip_position` launch value must match the physical tool. Commands
respect the live limits for the selected direction. Select the tip with
`fingertip:=silicone` (the default), `steel` or `knurled`. See
[stock configurations and device checks](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_description/doc/tool_configuration.md#three-finger-stock-configurations).

## Try without hardware

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=3fg25 backend:=fake start_rviz:=true
```

Move, Grip, Open and Close use the same controls as the real backend. The fingers accelerate, move and stop over time, using an approximate
unloaded motion profile. The standard silicone tips and mounting position 3 are
the showcase defaults. Use `fingertip_position:=1` or `2` for another mounting.

Add `fake_motion_mode:=instant` for immediate position changes. The fake backend
does not simulate contact or gripping force. Grip detection stays false. The
3FG25 remains evaluation support, with conventional diameter control only.

The fingertips contain Gazebo contact parameters. These are simulation inputs,
not guaranteed gripping-performance values; check and adjust them for your payload, surface condition, and simulator.
