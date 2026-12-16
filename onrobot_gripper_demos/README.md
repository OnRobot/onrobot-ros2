# OnRobot gripper showcases

This package provides one launch command for connecting to an OnRobot gripper
and opening or closing it from an RViz panel. See the repository
`GETTING_STARTED.md` for the complete safety, build, and operating procedure.

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 host:=192.168.1.1 port:=502
```

The launcher accepts model values `2fg7`, `2fg14`, `rg2`, `rg6`, `rg2ft`, `3fg15`,
`3fg25`, `vg10` and `vgc10`. The 2FG, RG and RG2-FT models support `control:=conventional` and
`control:=realtime`. Conventional three-finger control uses the diameter for the selected grip direction.

RG2-FT connects to the Compute Box over TCP. The separate
[Isaac controller bridge](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#rg2-ft-motion-and-fingertip-sensors)
provides simulated fingertip readings and IMU tilt. In both real and Isaac
realtime control, a closing approach can hold a target force after contact. See the [RG2-FT guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md).

The 3FG15 and 3FG25 also support `backend:=fake` for unloaded conventional motion.
For Move-only Isaac control, follow the [3FG simulation guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#3fg15-and-3fg25-unloaded-motion).
See the [3FG15 guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_3fg15/README.md) or [3FG25 guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_3fg25/README.md) for controls and limitations.
Three-finger support is available for evaluation only. For real control,
`fingertip_position` must match the physical mounting.
The showcase opens RViz with the matching control panel already configured.
Realtime layouts provide aperture Open, Close, and target controls together
with the velocity joystick for the selected model.

For 2FG conventional motion, the panel lets you set speed in m/s. The
`conventional_speed_percent` launch argument sets the default for commands
that omit velocity. It accepts 1-100 and defaults to 50%. The percentage
does not guarantee a particular speed in m/s:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=fake control:=conventional \
  conventional_speed_percent:=25 start_rviz:=true
```

If a lower-specification graphics system needs a lighter 2FG7 body visual, add
`visual_detail:=low`. This changes only the 2FG7 body visual mesh. Origins,
finger and fingertip visuals, collision meshes, joints, and control behavior
are unchanged. The default is `visual_detail:=detailed`.

The parallel-gripper fake showcases approximate unloaded movement, including acceleration
and slowing down near the target. Use `fake_motion_mode:=instant` for the
earlier immediate conventional response. See
[fake motion settings](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_hardware/README.md#fake-motion)
for the available modes and their limits.

The package starts the existing drivers, controllers, descriptions, and
RViz panels together. It does not access a gripper outside `ros2_control`.

## Vacuum showcase

VG10 and VGC10 use `backend:=real control:=conventional`, with the vacuum panel.
See [vacuum control](doc/VACUUM_CONTROL.md) for commands,
feedback and the explicit Release step. Vacuum simulation is not provided.

VGP20 has a separate [four-channel control launch and panel](doc/VGP20_CONTROL.md).
It provides real TCP control without a 3D model or suction simulation.

## Geometry viewers

These viewers show the selected geometry without connecting to hardware:

```bash
ros2 launch onrobot_gripper_demos rg2_display.launch.py
ros2 launch onrobot_gripper_demos rg2ft_display.launch.py
ros2 launch onrobot_gripper_demos vg10_display.launch.py
ros2 launch onrobot_gripper_demos vgc10_display.launch.py
ros2 launch onrobot_gripper_demos vgp20_display.launch.py
ros2 launch onrobot_gripper_demos hex_display.launch.py
```

Each model's README describes its finger, arm or cup settings. The model packages
contain the descriptions and control configuration. Optional GUI dependencies
belong to this package, so normal bringup can be installed without RViz.
The [HEX description](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_hex/README.md) explains its bare-sensor default
and optional standard changer parts. The [VGP20 description](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_vgp20/README.md)
shows the stock 16-cup assembly. Both are rigid geometry for evaluation, not
contact or suction simulations.

## Record and replay a session

For a bug investigation, use the
[diagnostic recording guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_bringup/doc/REPORTING_ISSUES.md).
It also captures raw feedback and command topics, so it is separate from the
state-only playback workflow below.

The showcase can record a state-only rosbag while you use a control panel.
The recorder saves joint states, typed gripper state, realtime state, live
limits, and diagnostics where available. For 3FG15/3FG25, it also requires
`diameter_controller/state`, which contains both diameters, the force setting
in percent and separate grip flags. It never records command, action, or service topics,
so the recording cannot command a gripper when it is replayed.
The accompanying `session.json` records the exact `robot_description` from the
running namespaced `robot_state_publisher`, its TF frame prefix and base
transform, firmware/profile identity observed at startup, and hashes for the
ROS source, asset layers, and Tool API library when those identities are
available. An unavailable identity is recorded as unknown; it is never guessed.
It also stores a checksum for each recorded state topic. Replay refuses a bag
if its state messages no longer match these checksums.
The recorder writes a `qos_profile_overrides.yaml` file and passes it to
rosbag2. State topics are recorded with a best-effort, volatile sensor-data
subscription so a filtered `/joint_states` publisher is not silently omitted
when recording starts before or after the showcase. These QoS settings affect only the recorder’s subscriptions. Publishers and
the list of topics allowed during replay stay the same.
Use `--description-file` only when recording from an existing exact expanded
URDF instead of a running showcase.
With `--backend isaac`, the recorder uses the simulation clock so playback
matches the sensor timestamps. For a fake showcase launched with
`use_sim_time:=true`, pass `--use-sim-time` to the recorder as well.
Stop the recording before you reset the simulation clock. Start a new recording after the reset.

Start the showcase in one terminal, then record from another terminal in the
same sourced workspace:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 host:=192.168.1.1 port:=502 \
  control:=conventional start_rviz:=true

ros2 run onrobot_gripper_demos record_gripper_session \
  --model 2fg7 --backend real --duration 30 \
  --output-dir recordings/2fg7-session
```

Use the RViz controls during the recording. A new output directory is required
for every recording. Stop the showcase after the recorder prints its completed
JSON report. For an open-ended recording, omit `--duration` and press
`Ctrl-C` in the recorder terminal; the recorder will finish the bag and write
the same report.
Shutdown allows 10 seconds to finish the bag and 3 seconds for forced cleanup;
forced termination, an early recorder exit, or unconfirmed cleanup marks the
recording as failed.

The same commands support `3fg15` and `3fg25` conventional sessions, and
RG2-FT motion sessions (`--model rg2ft`). RG2-FT recordings also contain both
fingertip sensors and IMU feedback; replay includes their force/torque view. Set
`--model` to the running model and choose a new output directory. Use
`--namespace` and `--frame-prefix` to match the running showcase. RViz uses
the same prefix in the live view and replay, for example `cell/tool/` or `arm_`.

Replay the saved session without a connected gripper:

```bash
ros2 run onrobot_gripper_demos replay_gripper_session \
  recordings/2fg7-session
```

Replay opens a temporary RViz layout containing the robot model and the
read-only **Force & State History** panel. It plays the saved joint and state
topics with the recorded ROS clock; it does not start `ros2_control` and does
not include a panel that can send commands. Useful presentation options are:

```bash
# Half speed, with the session repeating until Ctrl-C.
ros2 run onrobot_gripper_demos replay_gripper_session \
  recordings/2fg7-session --rate 0.5 --loop

# Validate and play the bag without opening RViz.
ros2 run onrobot_gripper_demos replay_gripper_session \
  recordings/2fg7-session --no-rviz
```

The history panel plots signed measured force when the selected model provides
that measurement (`2fg7` and `2fg14`). Invalid or stale samples are shown as
gaps, grip-detected periods are shaded, and changes in connection, mode, or
fault state are marked on the timeline. RG and 3FG models still show their
typed state and events, but their force setting is not presented as a
measured-force trace. The recorded 3FG diameter state is also available on
`diameter_controller/state` during replay; the history graph does not plot
its force percentage.

## Measure a realtime RTU path

The measurement command checks the complete path from a ROS command through
`ros2_control` and Modbus RTU to fresh measured state. It also checks automatic
Stop on stale input, explicit Stop, and a switch from conventional to realtime control and back. The gripper moves within the middle 20% of its live aperture range.
Clear and secure the fixture before running it.

Start the showcase with matching device, controller, and state rates:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=real control:=realtime start_rviz:=true \
  transport:=rtu serial_device:=/dev/ttyUSB0 \
  baud_rate:=1000000 rtu_parity:=even slave_id:=65 \
  realtime_update_rate_hz:=200 \
  controller_manager_update_rate_hz:=200 \
  state_publish_rate_hz:=200
```

In another sourced terminal, run:

```bash
ros2 run onrobot_gripper_demos measure_realtime_ros_path \
  --model 2fg7 \
  --serial-device /dev/ttyUSB0 \
  --baud-rate 1000000 --slave-id 65 --rate-hz 200 \
  --duration 60 --output realtime-rtu-2fg7-200hz.json
```

The command refuses TCP, fake hardware, a different model, or different serial
settings. A passing JSON report contains the measured device-cycle rate, fresh
state timing, health counters, observed travel, Stop result, and controller
states. Run only one Modbus master on the serial bus.

## Mounting demo

Launch the Dual Quick Changer with two simulated 2FG7s:

```bash
ros2 launch onrobot_gripper_demos mounting_assembly.launch.py mount:=dual
```

In another terminal, open one gripper and close the other. The commands use
aperture in metres and force in newtons. With these outward fingers, 35 mm
is nearly closed and 69 mm is nearly open.

```bash
ros2 action send_goal /left/gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand \
  '{command: {name: [grip_stroke], position: [0.035], effort: [40.0]}}'
ros2 action send_goal /right/gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand \
  '{command: {name: [grip_stroke], position: [0.069], effort: [40.0]}}'
```

To mount one 2FG7 on a HEX-E QC v3 instead of the normal Quick Changer, run:

```bash
ros2 launch onrobot_gripper_demos mounting_assembly.launch.py mount:=hex
```

The HEX socket holds the gripper's tool-side half. Enable **HEX sensing axes**
in RViz to see the frame at the black band. This demo does not publish force or
torque readings.

For a 45° or 90° bracket, use `mount:=bracket45` or `mount:=bracket90`.
Use the `/left` action for any single-gripper mount. Each gripper
publishes its measured opening on its own `gripper_state_broadcaster/state`
topic. This demo uses only the fake backend and does not connect to hardware.
