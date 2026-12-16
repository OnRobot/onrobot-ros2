# OnRobot gripper RViz plugins

This optional package provides operator panels for commissioning and
demonstrating OnRobot grippers in RViz:

- **Gripper Control** sends conventional goals for 2FG7, 2FG14, RG2, RG6
  and RG2-FT. **Stop** interrupts motion or requests idle after a completed
  goal. It does not command opening. Support a held object before using Stop.
  If there is no Stop response, motion stays disabled for that controller.
  Verify standstill independently before restarting a lost session.
- **Realtime Position and Velocity** sends aperture targets for the selected model,
  streams velocity commands, and sends Stop when a target
  is reached or the joystick is released; and
- **Force & State History** plots read-only typed state from a live session or
  a rosbag replay, including signed measured force where the state provides it,
  gaps where measurements are unavailable, grip detection, mode changes, and device faults; and
- **Three-Finger Control** sends the native external-diameter commands used by
  3FG models (evaluation-only ROS path);
- **Vacuum Control** provides A/B Grip, Idle and Release buttons, measured vacuum
  and connection recovery for evaluation VG10/VGC10 real hardware. See the
  [vacuum guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/doc/VACUUM_CONTROL.md);
- **VGP20 Control** provides A/B/C/D and all-channel Grip/Release, device status
  and recovery. See [VGP20 control](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_demos/doc/VGP20_CONTROL.md);
- **Fingertip Sensors** displays RG2-FT readings. You can tare both fingertips,
  apply proximity offsets and set the viewer's upright tilt reference. See the
  [RG2-FT guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md#fingertip-force-and-torque-in-rviz).

The panels use ROS actions, topics, and services only. They do not open a
device connection, so the same controls work with physical, fake, and
supported simulation backends.

The RG2-FT showcase also uses **SynchronizedRobotModel**, a robot display that
draws all links at the same transform time. It prevents uneven IMU and joint
updates from making the model appear to bend. See the
[IMU view](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md#show-imu-tilt-in-rviz) for timing and setup.

Start a configured panel through the showcase package:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 host:=192.168.1.1 port:=502 \
  control:=conventional start_rviz:=true
```

Both control panels show **Grip detected** below the aperture. **Yes** and
**No** report the gripper’s own detection signal, not an estimate from force.
**Unknown** means the panel has no current, valid gripper state.

On a physical RG2 or RG6, realtime **Close** also requests Stop when the
fingers stop moving and the gripper reports a grip. This can happen before
the aperture reaches the minimum. **Open** and **Send target** still use
the requested aperture.

For RG2-FT, **Force target** also sets the joystick's closing target, from 3-40 N.
Hold the slider towards Close to approach and then control force after contact.
Opening, releasing the slider or **Center / stop** ends force control. See the
[RG2-FT guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md#control-the-gripper) for firmware
requirements and the meaning of the displayed force.

Releasing the realtime joystick or selecting **Center / stop** calls the
controller's Stop service. Wait for fresh idle, stationary feedback before
pressing a motion control again. A jog pressed while stopping does not run later.
For headless clients, follow the
[realtime Stop procedure](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/reference/messages.md#stop-before-starting-another-move).

The panels wait for live state, controller availability, and device-provided
limits before enabling motion. The realtime position controls use the same live
aperture limits as the conventional panel. For 2FG, the velocity setting also
limits position-approach speed; for RG, position uses a model-bounded force
limit while velocity remains mechanism angular velocity. The position panel
shows whether the gripper is at the open limit, at the closed limit, or between
the limits; the button for an already-reached endpoint is disabled. On RG
models, both shared panels display the reported safety-switch state and inhibit
their command controls while a switch is pushed, has triggered, or a safety DC
error is present. The safety row stays hidden for 2FG models and other backends
that do not provide RG safety status.

For a namespaced or remapped realtime controller, the panel uses the
`stop` service next to the resolved `command` topic. If you give the topic
a different basename, set `realtime_stop_service` in the panel settings
to that controller's Stop service. Do not point it at another gripper.
If you rename the services, keep the pair together: for a Stop service
named `/cell/halt`, the panel checks `/cell/halt_status`.

## 2FG closing-force grip

For 2FG7 and 2FG14, the **2FG closing-force grip** group is enabled only when
fresh typed state advertises `realtime_force_control_available`. Select position
or velocity approach, choose a positive closing-force target, then press and
hold **Hold to grip**. Position approach uses the target aperture above, which
must be below the current aperture; velocity approach closes at the selected
velocity limit. Parameters are captured when you press the button. Target ranges
are 30-95 N for 2FG7 and 40-196 N for 2FG14. Closing force feedback is negative,
following the firmware convention; the target is positive.

Support the workpiece before stopping or opening. Neither control is safety-rated.
Releasing the button or losing focus stops force control. **Release / open**
requests Stop, waits for its acknowledgement, then opens to the live limit using
the configured positive position-force target. If state becomes stale or Stop
is not acknowledged, opening is cancelled. Use **Cancel opening** during this
wait to keep the gripper stopped. **Center / stop** only stops.
An approach without reported contact times out after
30 seconds. The panel displays the device's `grip_detected` flag, not a
prediction based on reaching a target. Validate actual force and retention
for your fingers and workpiece.

The fake backend exercises force-approach motion without a contact model:
force feedback is unavailable, and no grip contact is reported. The 2FG Isaac
joint bridge does not regulate force. RG2-FT uses its own bridge and the
position and velocity controls described above.

On RG2 and RG6, entering 0 in the conventional **Force limit** field selects
**Default** (10 N for RG2 and 20 N for RG6 in the standard setup). A higher
force setting also increases travel speed. To request a low force, enter a
positive value.

The conventional panel's 2FG force field uses the model's minimum nonzero
force (20 N for 2FG7 and 40 N for 2FG14) through the live conventional ceiling.
The panel selects that minimum by default; the API also accepts an explicit
zero to request the firmware minimum convention. For controllers that expose
conventional speed control, the panel provides **Max aperture speed** in m/s.
It is sent with the next Open, Close or Send target action. See
the [conventional speed panel guide](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/realtime-control.md#conventional-2fg-speed-panel).

For configured 2FG internal gripping, `grip_direction:=internal` makes the
conventional panel display the outer **Internal span**, with **Grip / expand**
and **Release / contract** controls. Stop never requests release. The panel
reads `gripper_state_broadcaster/contact_spans`; external joint-state values
retain their original meaning. See the
[configuration guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_description/doc/tool_configuration.md)
for launch and action examples.

## Panel routing and state history

For robot-mounted or multi-gripper workcells, the RViz node can remap each
panel through parameters. The conventional panel accepts `action_name`,
`limits_topic`, `gripper_state_topic`, and
`controller_manager_service`. The realtime panel accepts
`realtime_command_topic`, `realtime_state_topic`, `limits_topic`, and
`gripper_state_topic`. These parameters allow each panel
to control a namespaced gripper from a shared RViz process.
When RViz saves its configuration, these values are stored under that panel's
own `OnRobot panel settings` entry. Saved values take precedence over shared
RViz node defaults, so two panel instances can address different grippers
without parameter collisions.
Internal-grip panels additionally store `conventional_grip_direction` and `contact_spans_topic`.

By default, Gripper Control reads `gripper_state_broadcaster/state` in the
RViz node's namespace. Set `gripper_state_topic` if your broadcaster uses another
topic. Invalid or stale aperture feedback disables motion; unavailable effort
does not. The panel's startup log identifies its task resource, feedback topic
and action endpoint. The former `joint_states_topic` setting is no longer used.
Feedback must identify the configured task resource (`joint_name`, including
any prefix) and a supported parallel-gripper model.

The Three-Finger Control panel provides external/internal Move and Grip, force
percentage and Stop. See the [3FG control guide](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_gripper_controllers/README.md#three-finger-conventional-control).
It uses `diameter_controller/command` (action), `diameter_controller/state`, and
`diameter_controller/stop`. The saved `three_finger_command_topic` setting names
`<controller>/commands`; the panel uses that controller's action and state.
`gripper_state_topic` supplies the optional physical finger-angle display.
Set `task_resource` for a prefixed task GPIO; its default is `grip_diameter`.
The panel checks this resource and the 3FG model before using feedback.
Invalid or stale feedback disables motion. Stop remains available while the
controller's Stop service is reachable.

The optional `gripper_effort_marker` node draws force arrows from typed state.
For a looped or seekable recording, set its `replay_mode` parameter to `true`.
This only changes the read-only marker; command panels remain for live control.

The history panel is read-only. It subscribes to one typed
`onrobot_gripper_msgs/msg/GripperState` topic and does not subscribe to command,
action, or service interfaces. Its default topic is the relative
`gripper_state_broadcaster/state`, so a panel in a namespaced RViz launch
follows that namespace automatically. Set `gripper_state_topic` in the panel's
`OnRobot panel settings` entry when an absolute topic or a different routing is
needed. The conventional and realtime panels use the same relative-default
rule for their actions and state topics.

For 2FG7, 2FG14, RG2 and RG6, the panel plots finite measured force in newtons
when `force_valid` is true and `sample_age` is within the configured age limit.
This includes simulated RG contact force. Physical RG devices and the fake
backend do not provide measured contact force; their force remains unavailable.
3FG force percentages and unknown models are not plotted as newtons. Command
force targets are never measurements. Invalid, unavailable or stale samples
leave gaps, and the latest value becomes stale when the state topic stops.
Signed values and finite force spikes are preserved without clamping.

See the workspace Getting Started guide for the operating procedure.
