# OnRobot ROS 2 suite

`onrobot_ros2` groups all OnRobot ROS packages: model descriptions, hardware,
controllers, messages, bringup, RViz, MoveIt, Isaac integration and demos.
The supported grippers are 2FG7, 2FG14, RG2, RG6 and RG2-FT. The 3FG15,
3FG25 and vacuum tools are included for evaluation. For RG2-FT, use the
[motion package](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md) or the separate
[sensor collector](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft_sensor/README.md).
The [HEX E/H collector](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_hex_sensor/README.md) adds evaluation
force/torque acquisition separately from gripper motion.
Separate [HEX](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_hex/README.md) and [VGP20](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_vgp20/README.md)
descriptions add rigid geometry and mounting frames for evaluation.

After installing the Tool API and ROS dependencies and providing the matching
Isaac assets, build this package and its dependencies with
`colcon build --packages-up-to onrobot_ros2`. Follow the repository's
`GETTING_STARTED.md` for the complete installation procedure.

After sourcing the workspace, report the suite version with:

```bash
ros2 pkg xml onrobot_ros2 --tag version
```

This version matches the repository changelog's suite version. Component
packages retain their own versions. The installed `share/onrobot_ros2` directory
contains `package.xml`, this README and the suite's `CHANGELOG.md`.
