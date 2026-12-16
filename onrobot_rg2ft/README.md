# OnRobot RG2-FT

Use RViz to set fingertip opening, jog the gripper or hold a closing force after
contact. Connect to the Compute Box over TCP or run the [Isaac Sim 6.2 bridge](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#rg2-ft-motion-and-fingertip-sensors)
to try motion and sensor feedback. To [open and close the gripper without
hardware](#try-unloaded-fake-motion), use the fake backend. That demo does not
measure fingertip contact. This model does not support RTU or MoveIt execution.

The model includes the robot-side Quick Changer by default. To show the tool
on a separate mount, pass `robot_side_qc:=false` to the display, control or
showcase launch. See [Quick Changer assemblies](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_description/doc/quick_changer.md).

## Control the gripper

Secure the gripper, clear its travel and provide an independent stop. Use your
Compute Box's IP address in place of `192.168.1.1`. Run only one device owner:
stop web control and the standalone sensor collector before this launch.
[Install the matching Tool API and build the workspace](https://github.com/OnRobot/onrobot-ros2/blob/main/GETTING_STARTED.md#2-install-the-tool-api-and-build-the-workspace), then run one mode:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2ft backend:=real control:=conventional \
  host:=192.168.1.1 port:=502
```

Stop that launch before starting realtime control:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2ft backend:=real control:=realtime \
  host:=192.168.1.1 port:=502
```

The launch checks that the motion interface
is available and producing fresh gripper samples. The default TCP exchange rate
is 50 Hz. Add `realtime_update_rate_hz:=100` to poll at 100 Hz both while idle
and during realtime control (supported range: 20-100 Hz). Each fingertip wrench
topic publishes once per new usable measurement observed on that side. A faster
exchange does not change how fast the sensors sample or the gripper regulates force.
To check a grip, compare the force target with the measured fingertip
compression; an accepted command does not mean that the target force was reached.

The panel's **Native width** is the device-reported opening between the fitted
fingertips. Tested with backpack firmware 2.27. Targets use
metres and force settings use newtons. Realtime joystick speed uses mechanism
radians/second. Positive speed opens; negative speed closes. Set **Force target** to
3-40 N before using the joystick or the position buttons. Closing starts force
control after contact. Opening, releasing the joystick or **Center / stop** ends
force control. While holding the joystick towards Close, you can change the
force target without starting another approach.

The gripper regulates force after contact. The panel rejects an out-of-range
target rather than starting a speed-only move.
The Tool API also provides speed-only velocity with a zero force target.

The conventional action is `/gripper_controller/gripper_cmd`
(`control_msgs/action/ParallelGripperCommand`). It uses `grip_stroke` as its task
resource. Example target:

```bash
ros2 action send_goal /gripper_controller/gripper_cmd \
  control_msgs/action/ParallelGripperCommand \
  '{command: {name: [grip_stroke], position: [0.030], effort: [10.0]}}'
```

The default position tolerance is 3 mm. Small changes may not start motion;
the measured width remains visible. A result reports the actual position, not
an invented exact target. Conventional velocity limits are not supported.

Use **Center / stop** in the realtime panel or **Stop** in the conventional
panel. See [return to idle before changing fingertip settings](#return-to-idle-before-changing-fingertip-settings).
A connection or gripper-feedback fault
requires explicit recovery after valid feedback returns:

```bash
ros2 service call /recovery_controller/recover std_srvs/srv/Trigger '{}'
```

The host motion-feedback timeout is 500 ms. On a delayed connection, set
`motion_feedback_timeout_ms:=750` (allowed range 100-1000 ms). Increasing it
also delays host detection of missing feedback. It does not change the device
safety checks or the velocity command watchdog. The launch log reports whether
feedback expired, became unavailable or reported a gripper fault. Repeated
recovery requests are not a substitute for a stable connection.

Recovery does not resend the previous target.
Fingertip sensor errors do not disable healthy motion feedback. **Closing force**
shows the average compression from the usable fingertips, positive when squeezing
an object. With neither fingertip usable, the reading is unavailable. On real
hardware the gripper applies the force/torque zero. RViz shows the returned
readings; zeroing does not change the commanded force target.
Check each fingertip's full wrench for loads in other directions.

The physical joint published on `/joint_states` is
`right_outer_proximal_finger_joint`; other joints follow its URDF mimic relations.
`/gripper_state_broadcaster/state` carries the native task width, raw mechanism
angle, busy/grip flags and connection state. The command resource is a GPIO;
there is no virtual aperture joint. The visualization maps the reported opening
to the supplied fingertip geometry. Zero opening shows closed fingertips. The
raw mechanism angle remains available separately. The CAD opening at its upper
travel limit is about 99.6 mm; a 100 mm target uses that fully open pose.

## Show IMU tilt in RViz

Use this view only when no robot or other publisher supplies the gripper base
pose. It replaces the showcase's fixed base transform. To show measured tilt:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2ft backend:=real control:=conventional \
  host:=192.168.1.1 port:=502 visualize_imu:=true imu_ignore_yaw:=true
```

The view shows roll and pitch relative to gravity from the first fresh reading.
A gripper pointing down therefore appears pointing down at startup. Finger
movement still follows measured joint position. Translation stays fixed.
This view only changes the visualization and sends no gripper commands.

The showcase uses `world` for RViz's **Fixed Frame** and the camera's
**Target Frame**, so tilt remains visible. If you load your own RViz settings,
use `world` for both; selecting `base_link` makes the view follow the gripper.

The showcase's **SynchronizedRobotModel** display draws all links at one common
transform time. This keeps the body and fingers together when IMU and joint
updates arrive at different times. The view follows the slower stream and may
lag slightly. If updates stop, it holds the last complete pose and shows a
transform warning after 0.5 s. Replay uses the bag's clock. Pausing playback holds the pose; the IMU viewer
reports that no fresh readings are arriving. Control and recorded sensor
timestamps are unaffected.

The view uses tilt without adding heading changes, including when the gripper
is sideways. Both the real and simulated IMU provide tilt only.
`imu_ignore_yaw` remains accepted for existing launch commands and must be `true`.
Heading is fixed at zero; this is not a measured world pose. To make the current
tilt appear upright instead, request a new display reference while running:

```bash
ros2 service call /imu_gripper_pose/reset_reference std_srvs/srv/Trigger '{}'
```

The next fresh reading sets that reference. Restarting the viewer or rewinding
the simulation clock returns to the gravity-based view.

`/rg2ft/imu_state` publishes `onrobot_gripper_msgs/msg/Rg2FtImuState` through
the motion session, without another device connection. It includes the device
tilt quaternion, native acceleration including gravity, response time and
validity flags. The quaternion and acceleration have different axis conventions.
The pose view converts the tilt to the gripper's axes; the typed message keeps
the device values unchanged. The real backend provides no standard
`sensor_msgs/Imu` topic and no angular velocity or yaw measurement.
Stale or invalid IMU data stops pose updates and produces a warning; it does
not disable healthy gripper motion. A namespace prefixes these topics/services.

## View the gripper

Build and source the workspace, then run:

```bash
ros2 launch onrobot_gripper_demos rg2ft_display.launch.py
```

The slider moves both fingers and the covers. A joint angle of 0 radians
opens the simulated gripper; a native width of 0 m means closed. An angle of 1.1881
radians brings the supplied fingertip meshes together. These endpoints describe
the CAD geometry, not a calibrated hardware opening. Drag in RViz to rotate the
view. Set `start_rviz:=false` to use an existing RViz window.

To display a fixed pose without the slider:

```bash
ros2 launch onrobot_gripper_demos rg2ft_display.launch.py gui:=false joint_position:=0
```

Use `joint_position:=0.59405` for the middle pose or `joint_position:=1.1881`
for the closed pose. `namespace:=left_tool prefix:=left_` separates topics and
frame names when viewing multiple grippers.

## Mount on a robot

Include the macro and name an existing parent link:

```xml
<xacro:include filename="$(find onrobot_rg2ft)/urdf/onrobot_rg2ft_macro.xacro"/>
<xacro:onrobot_rg2ft prefix="tool_" parent="tool_flange"
                    origin_xyz="0 0 0" origin_rpy="0 0 0"/>
```

The macro preserves the supplied mount frame and linkage. The per-link masses
use the supplied measured values and total 0.954351 kg. The local center-of-mass
origins and inertia tensors remain provisional, particularly for the fingers.
The cover inertia tensors are uniform-density mesh estimates, not measured
hardware properties.
The body and its meshes use +Y aligned with `base_link` +Y. Its fixed mount
keeps the supplied body, finger and sensor-frame origins in their CAD-local
coordinates.
It has one independent joint, `tool_right_outer_proximal_finger_joint` in this
example. The remaining moving joints follow it through mimic relationships.
Use RG2-FT asset interface revision 2 with this description. If you have a
scene from the preview, update its mechanical link and joint paths to match
the finger markings. Keep the F/T frame IDs and sensor topics unchanged.

The geometry macro contains no control resources. The separate control Xacro
adds the task GPIO and physical joint interfaces for real, fake and Isaac control.

## Geometry and planning semantics

Coloured DAE meshes show the supplied surface materials. Collision geometry
uses STL meshes. The Quick Changer's convex pieces leave its mating recess open.
For arm planning, see [Use the grouped Quick Changer meshes in MoveIt](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_moveit_config/README.md#add-to-an-application).
Both fingertips share one detailed DAE visual,
including the black band and sensor-cover details, and retain their separate
collision meshes. The left collision mesh omits the band and a thin ring.
DAE and STL surfaces have different tessellations; visual colours do not define
contact materials or sensor locations.

The description contains 12 physical links, a fixed Quick Changer mating frame
and the following fixed reference frames:

| Frame | Parent | Position in parent (m) | Orientation |
|---|---|---|---|
| `imu_link` | `body_link` | `0.08525 0.024 0.00005` | RPY: -90, 90, 0 degrees; native acceleration axes |
| `left_finger_tip_center_link` | `left_finger_tip_link` | `0.04 -0.0105 0` | 90 degrees about the tip's X axis |
| `right_finger_tip_center_link` | `right_finger_tip_link` | `0.04 -0.0105 0` | 90 degrees about the tip's X axis |
| `left_ft_sensor_link` (finger marked L) | `left_finger_tip_center_link` | `0 0 0` | RPY: 0, 0, -90 degrees |
| `right_ft_sensor_link` (finger marked R) | `right_finger_tip_center_link` | `0 0 0` | RPY: 180, 0, 90 degrees |

Each F/T origin sits at the black band on the marked finger. Both measurement
frames have the same axes: +X, +Y and +Z point along `base_link` -Y, +Z and
-X, respectively. With the fingers up and the logo facing you, L is on your
right (base +X). The +Z axis of each fingertip-centre frame points into the gap.

The IMU frame is about 9 mm from the backpack's wide, finger-side
top, centred across its width and depth. Its native +X, +Y and +Z axes point
along `base_link` +X, -Z and +Y respectively. The location is approximate, not
a calibrated measurement. The `prefix` argument applies to all
frames. These transforms do not apply sensor bias or force calibration.

An optional SRDF macro adds the gripper group, open/closed states, passive mimic
joints and collision exclusions for directly adjacent links:

```xml
<xacro:include filename="$(find onrobot_rg2ft)/srdf/onrobot_rg2ft_macro.srdf.xacro"/>
<xacro:onrobot_rg2ft_semantic prefix="tool_"/>
```

Use the same prefix as the physical description. Review self-collision pairs
for the complete robot before planning. These semantics do not provide a MoveIt
controller, execution support or a calibrated aperture mapping.

## Sensor collection

The motion launch publishes `/rg2ft/state`, `/rg2ft/left_force_torque` and
`/rg2ft/right_force_torque` from the same device connection. The state includes
each fingertip's force/torque, proximity, status and update age. Standard
`geometry_msgs/msg/WrenchStamped` topics name the fingertip frames above and
keep the Compute Box signs. See [wrench topics and frames](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft_sensor/README.md#standard-wrench-topics-and-frames)
for the frame IDs and how to transform a wrench. Each wrench topic publishes only
when its fingertip has a fresh, valid reading. Receipt timestamps describe
host observation, not the time the sensor made its measurement.

`/diagnostics` reports each sensor independently. An unavailable proximity
sensor does not invalidate healthy force/torque or motion feedback. The typed
state retains unavailable values for diagnosis; check each channel's `usable`
flag before using it. A namespace prefixes all these topics.

The [RG2-FT collector](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft_sensor/README.md)
reads RG2-FT force/torque and proximity channels without running
a controller. Use the same `prefix` for the collector and description.
Run the collector separately from the motion launch.

## Return to idle before changing fingertip settings

Start the showcase with `enable_sensor_settings:=true`. Keep the gripper
stationary. Before requesting Stop, support any held workpiece. Remove all
external loads from the fingertips before you zero F/T or remove the bias.
In a fresh showcase, you can change the settings before you send any motion
command.

After a realtime move, click **Center / stop**. After a conventional move,
click **Stop**, even if the panel shows **Goal succeeded**. Completing the
last goal does not put the motion session in idle.

Keep the showcase running. Check for physical standstill and wait until the
reported control mode is `0` (idle) before using **Zero fingertip F/T** or
**Apply offsets**:

```bash
ros2 topic echo /gripper_state_broadcaster/state onrobot_gripper_msgs/msg/GripperState \
  --field active_mode --once --qos-reliability best_effort
```

For a namespaced showcase, prefix the state topic with its namespace. Wait
for the setting result and check the readback before requesting another move.

## Zero fingertip force/torque

To zero F/T once when a real motion showcase starts, remove external loads,
keep the gripper stationary and add `zero_force_torque_on_start:=true`:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2ft backend:=real control:=conventional \
  host:=192.168.1.1 port:=502 start_rviz:=true \
  zero_force_torque_on_start:=true
```

This option also enables sensor settings. It waits for healthy F/T feedback,
sends one zero request and starts the motion controllers only after confirmation.
If confirmation fails, the launch stops. It never
retries a zero request. Recovery does not zero the sensors again. The default
is `false`, so launching without this option leaves the bias unchanged.

To zero or remove bias later, [return to idle](#return-to-idle-before-changing-fingertip-settings)
and choose one operation.

To zero the current unloaded readings:

```bash
ros2 service call /rg2ft/zero_force_torque std_srvs/srv/Trigger '{}'
```

To remove the applied bias instead:

```bash
ros2 service call /rg2ft/unzero_force_torque std_srvs/srv/Trigger '{}'
```

Removing bias does not restore an earlier calibration. Both services use the motion
session's connection and reject active motion or unhealthy F/T channels.
Software cannot verify that external loads have been removed.

The operation waits up to 2 seconds for confirmation. One in-flight response
can extend that wait by its configured timeout. Stop interrupts between
transactions. A successful response confirms the exposed left bias setting
and subsequent healthy updates on both channels; it does not independently
confirm the right bias setting or calibration accuracy. During the operation,
F/T readings are unusable. If a write was sent but not confirmed, they remain
unusable until another explicit zero/unzero succeeds. No write is retried or
rolled back automatically. Proximity, IMU and motion feedback stay separate.


## Fingertip force and torque in RViz

Both motion showcases include a **Fingertip Sensors** panel with live
left/right proximity in mm, Fx/Fy/Fz in N and Tx/Ty/Tz in Nm. Each channel
shows `N/A` when its readings are unavailable or stale.

To tare both fingertips again without restarting, [return to idle](#return-to-idle-before-changing-fingertip-settings)
with the gripper unloaded. Click **Zero fingertip F/T**
and wait for confirmation. The panel does not tare automatically.

On the real RG2-FT, the realtime force controller uses the tared fingertip
readings. Taring changes its force feedback, not the force target you set.
In Isaac Sim, taring changes only the reported forces and torques. The simulated
controller still uses the original contact forces.

With `visualize_imu:=true`, hold the gripper in the pose you want to call
upright, including sideways. Click **Set current tilt as upright**. The pose
viewer uses the next fresh reading. Only the displayed tilt changes; this needs
no sensor-write permission and does not change gravity, yaw or IMU messages.

The panel also displays the configured left/right **Proximity offsets (mm)**.
To change them:

1. Launch with `enable_sensor_settings:=true` or the startup-zero option above.
2. [Return to idle](#return-to-idle-before-changing-fingertip-settings).
3. Enter the offsets. Allowed values are 0-3276.7 mm, in 0.1 mm steps.
4. Click **Apply offsets**. Both values are applied together. Check the panel
   for confirmation of the values read back.

Offsets can be applied even if a proximity sensor is unavailable. That does
not make its distance reading valid. A failed or timed-out request is not
retried. Check the current readback before making another request.
Confirmation refers to the current Compute Box configuration, not storage
across a restart. These controls work with a real motion session or the Isaac
bridge described below. Replay remains read-only.

Both motion showcases include a selector for left/right Fx, Fy, Fz, Tx, Ty and
Tz history. Force uses N and torque uses Nm. Changing the component clears the
plot. These are individual sensor measurements, not a scalar gripping force.
Unavailable or stale readings leave gaps.

The **Fingertip forces** display shows a blue arrow at the left sensor and an
orange arrow at the right sensor. Each arrow follows the measured force vector
in that sensor's frame, at 3 mm per newton. Disable the display in RViz to hide
it. Arrows disappear when fresh readings stop, including during zeroing or
paused replay. Torque remains available in the history selector.

Record motion, both sensors, diagnostics and IMU feedback in one session:

```bash
ros2 run onrobot_gripper_demos record_gripper_session \
  --model rg2ft --backend real --duration 30 \
  --output-dir recordings/rg2ft-session
```

Stop the motion showcase before replay:

```bash
ros2 run onrobot_gripper_demos replay_gripper_session recordings/rg2ft-session
```

Replay restores the robot model, sensor readings, fingertip plots and force
arrows. It contains only feedback and cannot send motion or settings commands. For a namespaced
showcase, pass the same `--namespace` and `--frame-prefix` when recording.

## Try unloaded fake motion

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2ft backend:=fake control:=conventional
```

Use `control:=realtime` for position control and the angular-velocity joystick.
Motion ramps up and slows near its target. The position force setting changes
the estimated unloaded speed. The approximation uses measurements from an unloaded RG2-FT;
it is not a contact or force model. Position changes of 2.3 mm or
less from rest do not move in this mode. The conventional action's 3 mm
tolerance still applies.

Fake motion provides joint and native-width feedback. It does not simulate
contact, grip detection, fingertip force/torque, proximity or IMU data. Sensor
plots therefore remain unavailable. `fake_motion_mode:=instant` skips the
ramps and position deadzone for tests. Neither mode connects to a device.

## Try Isaac simulation

Follow the [RG2-FT Isaac setup](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#rg2-ft-motion-and-fingertip-sensors)
to start the canonical USD and its controller, then launch the same showcase
with `backend:=isaac`. Both control panels use the native-width and angular
velocity conventions above. The Fingertip Sensors panel, force arrows and
history plot display simulated contact wrenches and proximity rays.

Isaac settings require `--enable-sensor-settings` on the bridge and
`enable_sensor_settings:=true` on the showcase. The startup-zero option also
works with Isaac. Bias and offsets last until the bridge exits; they do not
change hardware settings. Zeroing changes the displayed wrench, while the
simulation controller continues to use the original contact forces.
The [simulated IMU](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_isaac/README.md#simulated-rg2-ft-imu)
publishes orientation, angular velocity and acceleration, and supports the
optional RViz tilt view. Simulated contacts do not establish hardware force
calibration or payload capacity.
