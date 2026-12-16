# Supported devices and backends

The main platform is Ubuntu 24.04 amd64 and ROS 2 Jazzy. For any of the five
supported grippers, [open and close your model in RViz](../GETTING_STARTED.md#3-start-the-showcase).
This demo does not need a real gripper or Isaac Sim.
See the [Isaac guide](../onrobot_gripper_isaac/README.md) for simulator versions.

## Supported grippers

| Models | Conventional coordinate | Realtime | Available showcase backends |
|---|---|---|---|
| [2FG7](../onrobot_2fg7/README.md), [2FG14](../onrobot_2fg14/README.md) | Task aperture, m; conventional internal grip with a configured assembly | Position, linear velocity; external closing-force approaches on compatible real devices | Real TCP/RTU, fake, Isaac |
| [RG2](../onrobot_rg2/README.md), [RG6](../onrobot_rg6/README.md) | Compensated external task aperture, m | Position, mechanism angular velocity | Real TCP/RTU, fake, Isaac |
| [RG2-FT](../onrobot_rg2ft/README.md) | Device-reported fingertip opening, m | Position, mechanism angular velocity; closing force after contact on real and Isaac backends | Real TCP, unloaded fake, Isaac Sim 6.2 |

## Evaluation only

These packages ship in the same workspace. Their inclusion does not mean they
have the same support or tests as the five grippers above.

| Models | What you can try | Limit |
|---|---|---|
| [3FG15](../onrobot_3fg15/README.md), [3FG25](../onrobot_3fg25/README.md) | External/internal diameter in metres on hardware; unloaded motion with fake or Isaac | Isaac supports Move, not Grip. No realtime control. |
| [VG10 and VGC10](../onrobot_gripper_demos/doc/VACUUM_CONTROL.md) | Set vacuum percentage on channels A and B on hardware | No suction simulation or realtime control. |
| [VGP20](../onrobot_gripper_demos/doc/VGP20_CONTROL.md) | Four-channel TCP control on hardware; [view the 16-cup assembly](../onrobot_vgp20/README.md) | No suction simulation or realtime control. |
| [HEX E/H](../onrobot_hex_sensor/README.md) | Read a wrench over TCP; [view the sensor and its mounting frames](../onrobot_hex/README.md) | HEX-E acquisition and reconnect have device checks. HEX-H and sensor-axis qualification remain unverified. |

## Control and feedback

The parallel grippers use the standard `ParallelGripperCommand` action.
3FG uses the `ThreeFingerCommand` action for Move and Grip. Its conventional ROS path
is available for evaluation only. The [3FG15 fake showcase](../onrobot_3fg15/README.md#try-without-hardware)
and [3FG25 fake showcase](../onrobot_3fg25/README.md#try-without-hardware)
approximate unloaded Move commands. The
[Isaac 6.2 bridge](../onrobot_gripper_isaac/README.md#3fg15-and-3fg25-unloaded-motion)
supports Move with the selected stock fingers. It does not support Grip or force control.

For RG2-FT, the [motion launch](../onrobot_rg2ft/README.md) provides the RViz
controls, fingertip readings and IMU tilt in one session. If you only need
measurements, use the [standalone TCP sensor collector](../onrobot_rg2ft_sensor/README.md)
instead. Do not start both against the same Compute Box.

The HEX collector also provides diagnostics and opt-in zero/unzero services.
Isaac provides a fixed-base wrench example, not a simulator for the Compute Box.

Control availability depends on the connected firmware and finger profile.
Bringup reports the device identity and rejects incompatible realtime command
layouts. A version label alone is not an accuracy or timing guarantee.

Stock model-only launches use outward 2FG and standard inward RG mounting.
For supported alternatives, see
[Configure mounted fingers](../onrobot_gripper_description/doc/tool_configuration.md).
It distinguishes geometry-only selections from assemblies with the device
settings needed for real control. Replacing a mesh alone does not update
device settings, coordinate mapping or the USD.

Fake motion tests software interfaces, not contact. Isaac contact depends on
scene, drive and material settings. A passing example is not a calibrated
digital twin for arbitrary materials, custom fingers or payloads.
