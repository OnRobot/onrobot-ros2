# OnRobot ROS 2 documentation

**First motion without hardware:** [start the showcase](../GETTING_STARTED.md)
and [open and close your gripper in RViz](../GETTING_STARTED.md#4-open-or-close-the-gripper).
Choose the fake backend. You do not need Isaac Sim for this tutorial.

**Using another model or backend?** Check [Supported devices](supported-devices.md)
before installing simulator software. It lists what each evaluation model can
do as well as which grippers support the first-motion tutorial.

## Guides by task

| Task | Guide |
|---|---|
| Install and build | [Installation](installation.md) |
| Select a product and backend | [Supported devices](supported-devices.md) |
| Check a physical connection | [Hardware commissioning](hardware-commissioning.md) |
| Stream position, velocity or closing force | [Realtime control](realtime-control.md) |
| Inspect measurements and recover | [State, diagnostics and recovery](state-diagnostics-and-recovery.md) |
| Plan and execute | [MoveIt 2](moveit-integration.md) |
| Compose descriptions or replace fingers | [Descriptions and custom fingers](custom-fingers-and-description.md) |
| Simulate or connect Isaac to ROS | [Isaac Sim](isaac-sim.md) |
| Collect RG2-FT sensors | [RG2-FT sensor collector](../onrobot_rg2ft_sensor/README.md) |
| Read HEX force and torque | [HEX sensor collector](../onrobot_hex_sensor/README.md) |
| View or mount a HEX sensor | [HEX description](../onrobot_hex/README.md) |
| Control VGP20 vacuum channels | [VGP20 control](../onrobot_gripper_demos/doc/VGP20_CONTROL.md) |
| View the stock VGP20 geometry | [VGP20 description](../onrobot_vgp20/README.md) |
| Control RG2-FT and view sensor readings | [RG2-FT guide](../onrobot_rg2ft/README.md) |
| Collect and replay data | [Session recording and replay](session-recording-and-replay.md) |
| Investigate a problem | [Record a useful bug report](../onrobot_gripper_bringup/doc/REPORTING_ISSUES.md) |

## Reference

- [Launch parameters](reference/launch-parameters.md)
- [ROS interfaces](reference/ros-interfaces.md)
- [Message fields](reference/messages.md)
- [Hardware backends](../onrobot_gripper_hardware/README.md)
- [Controllers](../onrobot_gripper_controllers/README.md)
- [RViz panels](../onrobot_gripper_rviz_plugins/README.md)
- [Description profiles](../onrobot_gripper_description/README.md)

Package `doc/` directories contain the detailed procedures used to build the
rosdoc2/Sphinx documentation. Follow the links above to find the guide or
reference for your task.
