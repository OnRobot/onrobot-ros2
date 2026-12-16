# OnRobot 3FG15 ROS 2 package

URDF/Xacro, meshes, and conventional external/internal diameter control for the
OnRobot 3FG15. The ROS control is available for evaluation only.

To connect to a gripper and use the RViz controls, follow the
workspace Getting Started guide or run:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=3fg15 host:=192.168.1.1 port:=502
```

The reference configuration uses fingertip position 2. Provide
`fingertip_position:=1|2|3` if the physical fingertips have been remounted.
Choose the tip with `fingertip:=13_silicone` (the default) or another
[stock configuration](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_description/doc/tool_configuration.md#three-finger-stock-configurations).
Bringup checks or updates the device settings to match this selection.

## Try without hardware

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=3fg15 backend:=fake start_rviz:=true
```

The panel displays the selected external or internal diameter in millimetres
and sends ROS commands in metres. See the [conventional 3FG control guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_controllers/README.md#three-finger-conventional-control)
for Move, Grip, force percentage, Stop and action examples. The fingers
accelerate, move and slow near the target, using an approximate unloaded motion
profile. The showcase defaults to 13 mm silicone tips in mounting position 2.
Use `fingertip_position:=1` or `3` for another mounting.

Closing stops at the limit for the selected mounting, before the angled finger
carriers overlap. The panel uses this limit for Close and for its target range.
With real hardware, the command range also respects the device's limits and
configured tip diameter. Position feedback still shows the measured position.

Add `fake_motion_mode:=instant` for immediate position changes. The fake backend
does not simulate contact or gripping force. Grip detection stays false.
This remains evaluation support, with conventional diameter control only.

## Configure the description

The simplified description uses 13 mm silicone fingertips and fingertip
position 2 by default. Available options are:

- `fingertip_position:=1|2|3`, where 1 is 9 mm back, 2 is the default, and 3
  is 9 mm forward;
- `fingertip_material:=13_silicone|165_silicone|13_steel|10_steel|knurled`.

The package includes `simplemesh_onrobot_3fg15.urdf.xacro` and
`realmesh_onrobot_3fg15.urdf.xacro`.

The physical `finger_angle` joint starts at about 163 degrees when open.
Its closing limit depends on the mounting position because the angled carriers
can touch. This joint coordinate is separate from the contact diameter used
by the control panel and commands. The limits apply to the supplied standard
fingers; custom geometry needs its own limits.

The fingertips contain Gazebo contact parameters. These are simulation inputs,
not guaranteed gripping-performance values; check and adjust them for your payload, surface condition, and simulator.
