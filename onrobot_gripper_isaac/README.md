# Isaac Sim integration

`onrobot_gripper_isaac` integrates Asset Structure 3.0 USD assets and repeatable
Isaac Sim 6.1 integration checks for 2FG7, 2FG14, RG2, and RG6. ROS applications
continue to use the normal OnRobot `ros2_control` interfaces; the Isaac
adapter converts the task aperture to each asset's physical articulation
coordinate.

The [3FG15/3FG25 evaluation bridge](#3fg15-and-3fg25-unloaded-motion) adds
unloaded Move control in Isaac Sim 6.2. The [RG2-FT bridge](#rg2-ft-motion-and-fingertip-sensors)
adds RG2-FT position and velocity control, closing force after contact,
fingertip wrenches, proximity and IMU tilt in Isaac Sim 6.2.

## Asset dependency

The USD files are maintained in the separate, non-ROS `onrobot-isaac-sim`
repository (published as `onrobot-isaacsim` on GitHub). Before building from
source, provide it as a sibling of `onrobot-ros2` or as a nested checkout.
Both `onrobot-isaac-sim` and `onrobot-isaacsim` directory names are accepted.
From the asset checkout, run `git lfs pull` to download the USD files.
The build requires SimReady package version **2026.10.07_01 or newer** and
**interface revision 1** for 2FG7, 2FG14, RG2 and RG6, as declared in
`config/asset_repository.json`. It checks the package identities and all file
checksums. Older packages, unsupported interfaces and incomplete asset trees
stop the build with an explicit error.

The package version comes from the existing SimReady `package_id`. Its date
and numeric revision identify the asset release. The separate interface
revision covers entry points, articulation/joint names, SI coordinates and
kinematics used by ROS. Compatible material or drive-tuning releases can be
used without a new ROS release. Changes to joint names or coordinate definitions need a corresponding ROS
update. File hashes identify the exact installed assets
and test inputs; they do not restrict every installation to one release.
Before starting control, the bridge checks the composed joints, rigid bodies,
joint frames and mimic linkage, including overrides in stronger USD layers.

The bridge code is BSD-3-Clause. For a simulation model, use the license in
its `simready_usd/LICENSE.txt`. The new 2FG7, 2FG14, RG2, RG6 and RG2-FT
catalog assets use CC BY 4.0.

For a different checkout location, set `ONROBOT_ISAAC_ASSET_REPOSITORY` to
that repository directory before building or running source scripts. CMake
also accepts `-DONROBOT_ISAAC_ASSET_REPOSITORY=/path/to/onrobot-isaac-sim`.
Regular installations use their self-contained
`share/onrobot_gripper_isaac/assets` directory. Development builds using
`--symlink-install` require the source checkouts to remain available.

Entry points are at `assets/onrobot_<model>/simready_usd/onrobot_<model>.usda`.
After updating the asset checkout, rebuild `onrobot_gripper_isaac` and source
the installation again. Existing installations retain their installed copy.
Run the asset and application checks again after changing simulation tuning;
previous grasp and timing results apply only to the files tested.

## Start here

Build and source the ROS workspace, then validate the selected asset without
starting Isaac Sim:

```bash
ros2 run onrobot_gripper_isaac validate_asset_contract.py --model 2fg7
```

The command checks asset structure without running the simulation. It reports
runtime status as `not-published` because runtime results are not installed
with the package. Runtime reports are created only in the output
directory you choose.

For the shortest path to a moving model, follow
[Run a first gripper simulation](doc/FIRST_ISAAC_SIMULATION.md). For repeatable
checks and machine-readable results, continue with [Verify OnRobot grippers in
Isaac Sim](doc/ISAAC_SIM_VERIFICATION.md). The checks cover:

- PhysX articulation and kinematic checks;
- conventional and realtime ROS control;
- repeated 2FG and RG contact checks;
- read-only or explicitly bounded hardware-in-the-loop verification.

For an optional Isaac-only data experiment, see
[Simulated grip-setting experiment](doc/SYNTHETIC_GRIP_LEARNING.md). It records
PhysX outcomes and saves the trained model at several stages. It then compares
a baseline setting with the selected setting in a new simulation run. The
comparison uses an environment that was excluded from training. It does
not replace asset validation or claim hardware calibration.

For a real-device shadow or bounded HIL check, use the model-specific guides
for [2FG7](doc/RVIZ_ISAAC_2FG7_DEMO.md), [RG2](doc/RG2_HIL_GUIDE.md) or
[RG2-FT](#mirror-a-real-rg2-ft). These checks require a physical gripper.

For a robot-free table pickup and pendulum demonstration, see
[Physical-motion showcases](doc/PHYSICAL_MOTION_SHOWCASE.md#pick-a-workpiece-from-a-table).

## Read a simulated HEX wrench

Source your ROS workspace, then start the fixed-base HEX load example with
Isaac Sim's Python. This example does not connect to a Compute Box.

```bash
bridge="$(ros2 pkg prefix onrobot_gripper_isaac)/lib/onrobot_gripper_isaac"
"$ISAAC_SIM_DIR/python.sh" "$bridge/run_hex_wrench_demo.py" --variant E \
  --mass-kg 0.5 --offset-x-m 0.05 --duration 60
```

From a second sourced terminal:

```bash
ros2 topic echo /hex_sensor/wrench geometry_msgs/msg/WrenchStamped \
  --once --qos-reliability best_effort
```

Expect about -4.905 N on Z and +0.245 N·m on Y for this load. The frame is
`hex_sensing`. The stamp is simulation time; no samples are sent while
physics is paused. The demo does not publish `/clock`. To see the wrench
in RViz, run `ros2 launch onrobot_gripper_demos hex_display.launch.py`
and enable **Device wrench**. A real collector uses the same topic:
stop it or give the demo a separate `--namespace`. Use `--frame-id` only
to match a prefixed name for the same sensing frame, not to change coordinates.
The model axes do not establish the signs on a physical HEX.

## RG2-FT motion and fingertip sensors

Build against an asset checkout containing `assets/onrobot_rg2_ft` and
`tools/rg2_ft`, then source the ROS workspace in both terminals. The build
installs those files with their relative paths intact. The RG2-FT asset uses
interface revision 1. Use the matching OnRobot asset release for this bridge.

In the first terminal, set `ISAAC_SIM_DIR` to your Isaac Sim 6.2 installation:

```bash
ISAAC_PACKAGE_PREFIX="$(ros2 pkg prefix onrobot_gripper_isaac)"
"$ISAAC_SIM_DIR/python.sh" \
  "$ISAAC_PACKAGE_PREFIX/lib/onrobot_gripper_isaac/run_rg2ft_ros_bridge.py" \
  --gui --with-workpiece --enable-sensor-settings
```

This opens the canonical RG2-FT with a free 0.468 kg block and starts physics.
Omit `--with-workpiece` for unloaded motion. The default engine is PhysX;
`--engine newton` selects the Newton/native MuJoCo scene. Do not open a second
controller panel for the same articulation.

For a tool-only assembly, add `--no-robot-side-qc` to the bridge command
and `robot_side_qc:=false` to the ROS launch below. Both default to the
assembled mount.

For a namespaced bridge, match `--namespace` and `--frame-prefix` to the
showcase's `namespace` and `frame_prefix` arguments.

In the second terminal:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2ft backend:=isaac control:=conventional \
  enable_sensor_settings:=true
```

Use Open, Close or Send target. Stop this ROS launch and relaunch with
`control:=realtime` for position commands and the angular-velocity joystick.
The RG2-FT always uses its native controller; the `isaac_controller` selector
for the other four models does not select a different RG2-FT controller.

The ROS command is fingertip opening in metres, with targets of 0-0.100 m.
The bridge maps it to the CAD fingertip gap through the physical joint angle.
This differs from the standalone Isaac panel's endpoint-normalized width.
Position force is 0.05-40 N. Realtime velocity also accepts a force target of
3-40 N to hold force after closing contact; zero selects speed-only motion.
Opening and Stop end the force hold. Simulation controls and reports the mean
pad normal force. The real gripper measures compression with its fingertip
F/T sensors. The two fingertip wrenches remain separate. This controller is an
approximation, not a calibration of hardware force or payload capacity.

`/rg2ft/state` carries a contact wrench and proximity ray distance for each
marked finger. The two wrench topics use the same measurement frames and
axis directions as hardware. Acquisition timestamps use
simulation time. Pausing physics makes the readings unavailable without
inventing new measurements. No-hit proximity rays are unavailable, not zero.
If the realtime command stream expires while the bridge is connected, a
successful Stop does not hide fresh sensor readings. Recover before sending
another move or changing sensor settings.
For recordings of `/rg2ft/state` alone, check `collector_version`.
`isaac-rg2ft-2` uses finger markings and measurement axes;
`isaac-rg2ft-1` uses CAD pad names and the inward-facing contact axes.
See the
[sensor panel and settings](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md#fingertip-force-and-torque-in-rviz)
for units, offsets and zeroing.

The bridge publishes `/clock` and the measured `world` to `base_link` transform
so RViz follows base movement too. Both processes must share `ROS_DOMAIN_ID`.
Use matching `--namespace` / `namespace` and `--frame-prefix` / `frame_prefix` values
for multiple tools in one scene. Run only one `/clock` publisher for that scene;
pass `--no-clock` to the other conventional or RG2-FT bridges.
Independent Isaac scenes must use different `ROS_DOMAIN_ID` values, each with
its matching ROS launch. Namespaces do not separate `/clock`, and independent
clocks in one domain can interrupt motion. `--no-base-pose` disables the base
transform when another publisher owns it.

The startup log prints the ROS domain, namespace and IMU status topic. If ROS
cannot see any bridge topics, check that both terminals use the same domain,
source the same workspace, and start the installed `run_rg2ft_ros_bridge.py`.
Sensor and controller errors are reported in the Isaac bridge log.
The bridge also publishes command-timeout counts and reasons on the namespace's
`diagnostics` topic. See [command timeouts](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/state-diagnostics-and-recovery.md#command-timeouts).

### Simulated RG2-FT IMU

The bridge publishes `sensor_msgs/msg/Imu` on `rg2ft/imu` at 150 Hz of
simulation time. Orientation contains roll and pitch only; heading is set to
zero, as with the real device. Angular velocity (rad/s) and acceleration (m/s²)
use `imu_link` axes.
Acceleration includes gravity: about 9.81 m/s² at rest and zero in free fall.
Frame prefixes are applied to `imu_link`. Covariances are zero, meaning unknown.

These ideal readings come from actual simulated motion at the sensor location.
They include no noise or drift. Pause or invalid feedback stops IMU publication;
`rg2ft/imu_state` continues to report that the last reading is unusable. Its
`received_time` is the simulation acquisition time. Like the real device,
simulation also sets `yaw_observed` to false.

```bash
ros2 topic echo /rg2ft/imu --once --qos-reliability best_effort
```

RViz normally follows the measured simulation pose, including translation. To
use the IMU tilt view instead, add `--no-base-pose` to the Isaac bridge
command and `visualize_imu:=true` to the showcase launch. Both are required so
only one publisher controls `world` to `base_link`. The tilt view always ignores
heading and keeps translation fixed. Roll and pitch follow gravity from startup,
so the supplied scene's downward-pointing gripper also points down in RViz.

To try a tilt with the supplied standalone scene, run this in Isaac's Script
Editor while physics is playing. It changes the existing base controller's
target; the IMU still measures the resulting physical motion.

```python
from scipy.spatial.transform import Rotation
from tools.rg2_ft import plane_runtime

mover = plane_runtime.prepare_rg2_ft_motion()
initial_orientation = mover.orientation.copy()
mover.orientation = (Rotation.from_euler('y', 20, degrees=True) *
                     Rotation.from_quat(initial_orientation)).as_quat()
```

Run `mover.orientation = initial_orientation` to return to the original pose.

### Pausing and recovery

The default state and command-lease timeout is 250 ms of wall time. For a slow
local simulation, increase `--timeout` on the bridge and
`isaac_state_timeout_ms` on the ROS launch to matching values, at most 2 seconds.
This also delays missing-command detection. Pause, lost commands or invalid
feedback stop motion and require recovery after fresh stationary feedback
returns:

```bash
ros2 service call /recovery_controller/recover std_srvs/srv/Trigger '{}'
```

Send a new command after recovery. An old target is never resumed automatically.
Stop holds the current opening; it does not guarantee retention of a payload.

### Mirror a real RG2-FT

The hardware-in-the-loop (HIL) runner reads the gripper's measured joint
position through ROS 2. It updates the PhysX model and checks the linkage
after each physics step. This checks motion, not simulated force or timing.

Secure the unloaded gripper, clear its full travel and keep a way to remove
power within reach. Stop other clients before you start. Source the same
workspace in two terminals. Use the same ROS domain in both.

In the first terminal, replace `COMPUTE_BOX_IP` with the Compute Box address.
Run one real backend. Do not start a second bridge or a simulated backend.

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=rg2ft backend:=real host:=COMPUTE_BOX_IP port:=502 \
  control:=conventional namespace:=rg2ft_hil start_rviz:=false \
  zero_force_torque_on_start:=false enable_sensor_settings:=false
```

In the second terminal, set `ISAAC_SIM_DIR` to the directory that contains
Isaac Sim's `python.sh`. Start with a read-only check. Neither command
requests motion.

```bash
out=$(mktemp -d)
hil="$(ros2 pkg prefix onrobot_gripper_isaac)/lib/onrobot_gripper_isaac/run_hardware_in_loop.py"
ros2 run onrobot_gripper_isaac run_hardware_in_loop.py \
  --model rg2ft --namespace rg2ft_hil --ros-preflight-only --duration 2 \
  --output "$out/preflight.json"
"$ISAAC_SIM_DIR/python.sh" "$hil" --model rg2ft --namespace rg2ft_hil \
  --duration 15 --output "$out/shadow.json"
```

Check that both reports say `"status": "passed"` at the top level and that
the initial aperture matches the real gripper. A stationary shadow checks
only the starting pose.

At full opening, the RG2-FT can report slightly more than 100 mm. The
read-only checks keep the measured aperture and compare the joint with
the fully open CAD pose. Motion checks still require the starting aperture
and target to be within the live command limits.

For all models, read-only preflight and shadow runs warn about missed
hardware polling deadlines. Check `hardware_health_delta.missed_deadlines`
in each report for the count since readiness. A pass does not verify timing.
Stale feedback, failed hardware cycles, reconnects and watchdog stops still
fail the check. If the runner commands motion or Stop, any new missed
deadline also fails the run.

**The next command moves the real gripper.** Only run it after both checks
pass and while you can supervise the unloaded gripper. It requests an 8 mm
change in aperture at 3 N and then requests the starting aperture. The
runner accepts 7 to 10 mm of requested travel and a goal tolerance of 3 mm.

```bash
"$ISAAC_SIM_DIR/python.sh" "$hil" --model rg2ft --namespace rg2ft_hil \
  --enable-hardware-motion --confirm-model rg2ft --hardware-control conventional \
  --travel 0.008 --effort 3 --gui --output "$out/motion.json"
```

Check the measured outward and return apertures in `motion.json`. On failure,
verify standstill before inspecting the gripper. The runner does not command
a return after a failed check. Stop the ROS launch with Ctrl+C when finished.

<a id="2fg7-conventional-control"></a>

## Parallel-gripper conventional control

Select `isaac_controller:=conventional` to use the native PhysX conventional
controller with standard silicone 2FG7/2FG14 fingers in either mounting or standard
inward rubber RG2/RG6 fingertips without extensions. Standard aluminum 2FG7 tips
and inward-mounted X-shaped rubber RG2/RG6 tips are experimental options. The default remains
`joint_drive`. Custom fingers, extensions, internal grip and
realtime control are rejected. Aperture is the full opening between the contact surfaces.
The action rejects targets outside the selected model's limits before replacing
an active goal. A zero force request selects the configured default.

Aluminum-tip motion, contact and release have been checked, but force accuracy
has not passed qualification. Do not use these demonstrations to establish
friction or payload limits.

| Model, tips and mounting | Aperture (m) | Physical coordinate | Requested force (N) | Default force (N) |
|---|---|---|---|---|
| 2FG7 silicone, outward (default) | 0.033-0.071 | 0-0.019 m | 20-140 | 20 |
| 2FG7 silicone, inward | 0-0.037 | 0.0005-0.019 m | 20-140 | 20 |
| 2FG7 aluminum, outward (experimental) | 0.035-0.073 | 0-0.019 m | 20-140 | 20 |
| 2FG7 aluminum, inward (experimental) | 0.001-0.039 | 0-0.019 m | 20-140 | 20 |
| 2FG14 silicone, outward (default) | 0.055-0.105 | 0-0.025 m | 40-280 | 40 |
| 2FG14 silicone, inward | 0.00498-0.05498 | 0-0.025 m | 40-280 | 40 |
| RG2 standard rubber | 0-0.097693 | 0.080932-1.222778 rad | Greater than 0, at most 40 | 10 |
| RG6 standard rubber | 0-0.143800 | 0.062524-1.192800 rad | Greater than 0, at most 120 | 10 |
| RG2 X rubber, inward (experimental) | 0-0.1008 | 0.083661-1.313601 rad | Greater than 0, at most 40 | 10 |
| RG6 X rubber, inward (experimental) | 0-0.1508 | 0.057524-1.297849 rad | Greater than 0, at most 120 | 10 |

Build against an asset checkout containing model-aware `isaac_two_finger_controller.py`
and `two_finger_scene.py` helpers for 2FG, or `isaac_rg_controller.py`,
`rg_controller.py` and `rg_scene.py` for RG. Older compatible assets still build the default
joint-drive bridge; selecting conventional control without supported helpers
fails before scene creation.
Source ROS Jazzy and the installed OnRobot workspace in **both terminals**.
The generated message libraries and their ROS dependencies must be available
before starting Isaac. Do not change library paths inside a running Isaac
process to repair a missing dependency.

Start the native bridge with Isaac Sim 6.2 and PhysX:

```bash
export ISAAC_PACKAGE_PREFIX="$(ros2 pkg prefix onrobot_gripper_isaac)"
"$ISAAC_SIM_DIR/python.sh" \
  "$ISAAC_PACKAGE_PREFIX/lib/onrobot_gripper_isaac/run_conventional_ros_bridge.py" \
  --model 2fg7 --gui
```

Select `--model 2fg14`, `--model rg2` or `--model rg6` and the matching
`model:=` value in the ROS launch below. Both sides must select the same model
and finger configuration.
The runner defaults to 2FG7 and 240 Hz.
For inward 2FG fingers, add `--mounting inward` to the bridge command and
`mounting:=inward` to the ROS launch. Both use external closing grip.
For aluminum 2FG7 tips, add `--fingertip standard_aluminum` to the bridge command
and `fingertip:=standard_aluminum` to the ROS launch. Combine these with the
mounting arguments for inward aluminum tips. The asset release must include
the selected assembly and its controller helpers.

For X-shaped rubber tips, select `--model rg2 --fingertip x_rubber` or
`--model rg6 --fingertip x_rubber` on the bridge and use the same
`model:=` and `fingertip:=x_rubber` on the ROS launch. Both use inward mounting.
This selection requires an asset release with the RG X assembly, its manifest
and the matching `rg_configuration.py` helper.

For an RG2 with only the tool-side Quick Changer, add
`--no-robot-side-qc` to the bridge and `robot_side_qc:=false` to the ROS launch.

Then start the standard action and panel:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=isaac isaac_controller:=conventional \
  control:=conventional
```

Use Open, Close and Send target in the conventional panel. Cancel an active
action through its client to stop motion. For 2FG, the speed field uses full aperture m/s. The action uses the same SI conversion and typed
SDK calibration as conventional control; the simulator selects an explicit
simulated profile. Speed is an unloaded estimate, with the existing minimum
speed and force-dependent ceiling. Power, firmware and electrical diagnostics
remain unavailable. The valid conventional speed context does not represent
a measured supply-power setting.

RG force selects the unloaded trajectory and a torque limit. It does not use a
force-feedback regulator or provide independent conventional speed control.
Leave `command.velocity` empty for RG; a nonempty array is rejected. RG physical
joint state and MoveIt use the actual linkage angles in radians, including the
nonzero closed-contact angle. The planning envelope matches the native asset.
RG6 rejects 60 Hz; use the default 240 Hz for both RG models. RG2 contact accuracy
at 60 Hz remains unverified because of the retained mimic-error limitation.

`force` is actual simulated sensor feedback at one jaw: a positive contact
magnitude for RG and signed negative for 2FG closing.
It is not the requested force or generalized drive effort. Real RG devices
do not provide this contact-force measurement. Simulated contact does not
establish calibrated force accuracy or rated payload performance. Action result effort
retains the requested effort; use the typed gripper state for measured force.
Native force hold with contact reports `grip_detected`; a blocked aperture does not become a
reached target. The action reports a stall when motion remains below its
configured threshold. Use 240 Hz for the demonstration.
The existing 2FG14 bilateral-force exception at 120 Hz and 280 N and the 2FG7
bilateral-force bias remain; selecting a ROS bridge does not change those limits.
Standalone inward silicone contact and release were demonstrated at 40 N for both
2FG models. At 160 N, the inward 2FG14 exceeded the bilateral force tolerance.
The force ranges in the table specify accepted requests. Accuracy under load
across those ranges remains unverified.

For MoveIt, start this launch **instead of** the showcase:

```bash
ros2 launch onrobot_gripper_moveit_config moveit_gripper.launch.py \
  model:=2fg7 backend:=isaac isaac_controller:=conventional
```

Use the same `mounting:=` and `fingertip:=` arguments as the native bridge.
MoveIt commands `finger_stroke` in metres for 2FG or `finger_joint` in radians
for RG through the physical gripper adapter.
Feedback comes from the physical joint; application actions continue to use
full aperture. Do not run the legacy joint bridge on the same articulation.

The bridge binds one ROS client per simulation generation. Retries do not
restart motion. Stop completion requires fresh measurements of both fingers,
not publication or command acknowledgement. The default wall-time lease is
250 ms, with a servicing margin that may stop earlier. If the application
pauses servicing, the next physics callback cancels the goal before applying a
new drive output. Pause, feedback loss and session changes require explicit
recovery and a new goal. After timeline Stop, restart the bridge, wait for
fresh idle feedback and use the existing recovery service or panel. Recovery
never resumes the earlier goal.

The bridge uses namespace-relative `isaac_conventional_commands` and
`isaac_conventional_states` topics. Both processes must share a ROS domain and
working DDS discovery. The commands above use an empty namespace so the supplied
RViz RobotModel can receive `/robot_description`. For namespace isolation, set
`--namespace` on the bridge and `namespace:=` on the ROS launch to the same value.
The supplied RobotModel display needs separate topic configuration when using a
namespace.

### Use a bridge in your own scene

An application that already owns a scene can start the matching native gripper
controller, then construct `RosConventionalBridge(node, controller, model=...)`
from `run_conventional_ros_bridge.py`. The class uses the existing scene and
ROS node. The command-line runner above creates a standalone scene instead.
For a configured 2FG controller, pass the matching `assembly` to the native
controller and `configuration` to the ROS bridge:

| Fingers | Native `assembly` | ROS bridge `configuration` |
|---|---|---|
| 2FG7/2FG14 inward silicone | `inward_standard_silicone` | `standard_inward` |
| 2FG7 outward aluminum | `outward_standard_aluminum` | `aluminum_outward` |
| 2FG7 inward aluminum | `inward_standard_aluminum` | `aluminum_inward` |

For RG2/RG6 X tips, use the native `config_for_assembly(model, fingertip='x_shape')`
and pass `configuration='x_rg'` to the bridge. The bridge checks the selected
configuration before it accepts motion.
Follow the asset repository's mounting instructions when attaching a gripper
to a robot, and give each articulation one controller.

Run the ROS executor and bridge on the application's simulation thread. Use a
single-threaded executor and call `bridge.service()` before advancing physics.
Use nonblocking executor calls and leave time for the next physics update.
Give each tool its own ROS namespace. Set `publish_clock=False` when another
bridge or the application publishes the scene's clock.

Call `bridge.close()` before replacing it or its native controller. This stops
motion and removes the bridge's subscriptions, publishers, timer and callbacks;
the caller's ROS node remains available. Retry `close()` if cleanup reports an
error. If initialization raises `BridgeInitializationError`, its `bridge`
attribute retains the partially initialized bridge for that cleanup retry.
After timeline Stop, create a new controller and bridge before sending new
commands. Keep the recovery behavior described above.

## 3FG15 and 3FG25 unloaded motion

Isaac Sim 6.2 supports evaluation of **Move** control for 3FG15 and 3FG25.
It uses the measured unloaded motion profile and the selected stock fingers.
Grip, force control and realtime commands are not available on this backend.
The RViz panel disables Grip and the force setting. Force measurements remain
unavailable; contact that stops a Move reports an obstruction.

Build against an asset checkout that includes `isaac_three_finger_controller.py`.
In a terminal with the ROS workspace sourced, start Isaac first:

```bash
export ISAAC_SIM_DIR="$HOME/projects/isaacsim/_build/linux-x86_64/release"
export ISAAC_PACKAGE_PREFIX="$(ros2 pkg prefix onrobot_gripper_isaac)"
"$ISAAC_SIM_DIR/python.sh" \
  "$ISAAC_PACKAGE_PREFIX/lib/onrobot_gripper_isaac/run_three_finger_ros_bridge.py" \
  --model 3fg15 --finger-position 2 --fingertip 13_silicone --gui
```

In another sourced terminal, launch the matching ROS showcase:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=3fg15 backend:=isaac control:=conventional \
  fingertip_position:=2 fingertip:=13_silicone
```

Use **Move**, **Open**, or **Close** in the panel. Select External or Internal
to choose the diameter between the inner or outer tip faces. Both use Move;
neither requests a force grip. For 3FG25, use `3fg25`, position `3`, and
`silicone` in both commands. All stock selections are listed in the
[configuration guide](../onrobot_gripper_description/doc/tool_configuration.md#three-finger-stock-configurations).

Keep the simulation running. A pause or loss of command or state messages
stops motion and requires explicit recovery. Resume physics and run:

```bash
ros2 service call /recovery_controller/recover std_srvs/srv/Trigger '{}'
```

Wait for Ready before sending a new Move. Recovery does not resume the old
target. After pressing Isaac's timeline Stop, restart the bridge and ROS launch.
For multiple grippers, give the bridge `--namespace` and the launch `namespace`
the same value, and include it in the service name. Run one clock publisher
per simulation scene.

For MoveIt, replace the showcase launch with
`ros2 launch onrobot_gripper_moveit_config moveit_gripper.launch.py model:=3fg15 backend:=isaac`.
MoveIt uses `fingertip_material` instead of `fingertip`. Match the bridge's
tip and position as described in the
[three-finger positioning guide](../onrobot_gripper_moveit_config/README.md#three-finger-unloaded-positioning).
The default joint-drive path for the four parallel-gripper models uses
`run_ros_bridge.py`. Use the matching ROS hardware adapter and source its
workspace before starting the bridge. See the [joint-drive interfaces](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/reference/ros-interfaces.md#isaac-bridge-interfaces)
if you have a standalone client that sends plain joint targets.

## Assets and coordinates

| Model | Driven USD joint | ROS task coordinate | Realtime velocity coordinate |
|---|---|---|---|
| 2FG7 | `finger_stroke` | external aperture in metres | aperture velocity in m/s |
| 2FG14 | `finger_stroke` | external aperture in metres | aperture velocity in m/s |
| RG2 | `finger_joint` | compensated external aperture in metres | mechanism angular velocity in rad/s |
| RG6 | `finger_joint` | compensated external aperture in metres | mechanism angular velocity in rad/s |

`grip_stroke` is a ROS task coordinate, not another USD degree of freedom.
The 2FG assets contain the physical leader and mimic follower. RG assets
contain the angular leader and their complete mimic linkage. Each asset provides stable USD prim paths for finger attachments; custom geometry, mass,
collision, contact, limits, calibration, and validation remain the custom
finger author's responsibility.

## Runtime tools

| Executable | Purpose |
|---|---|
| `run_articulation_test.py` | Exercise and verify physical articulation endpoints |
| `run_kinematic_qualification.py` | Verify the ROS/Isaac conventional and realtime paths |
| `run_2fg_dynamic_contact_test.py` | Repeat the declared 2FG external-pinch fixture |
| `run_rg2_tip_contact_test.py` | Exercise the RG linkage and hard-contact recovery |
| `run_drive_step_response.py` | Record joint motion after a command, with no workpiece |
| `run_workpiece_showcase.py` | Pick up, swing, replace, and release a rigid cube without ROS |
| `run_synthetic_grip_learning.py` | Collect simulated outcomes and train a grip-setting selector |
| `run_conventional_ros_bridge.py` | Run conventional control for standard 2FG7, 2FG14, RG2 and RG6 in Isaac Sim 6.2 |
| `run_ros_bridge.py` | Connect the standard ROS adapter to one parallel-gripper articulation |
| `run_three_finger_ros_bridge.py` | Run 3FG15/3FG25 unloaded Move control in Isaac Sim 6.2 |
| `run_hardware_in_loop.py` | Mirror measured hardware or run an explicitly bounded check |
| `validate_payload_retention_results.py` | Check that all required payload tests passed with the expected assets and settings |
| `validate_physical_motion_results.py` | Check that live showcases passed with the expected assets and motion |

## What the tests establish

Run the documented checks to produce results for the exact installed assets and
runtime. A result from another asset, fixture, runner, or Isaac version does not
validate the files currently installed on your machine. The model configuration
files under `config/` define the test inputs and expected results.

The installed asset check validates structure, file references, and the ROS
description mapping. Runtime reports are created in the output directory you
choose; they are not part of the installed package.

These tests do not establish:

- calibrated simulated gripping force;
- hardware-equivalent drive gains or timing;
- arbitrary workpieces, materials, or custom fingers;
- internal gripping; or
- a gripper mounted in an arbitrary robot articulation.

ROS force measurements remain unavailable in simulation until a calibration
relates PhysX contact values to hardware force measurements. Test fixtures may observe contact internally
without exposing that value as a calibrated ROS measurement.

## Hardware ownership

During hardware-in-the-loop tests, only the real ROS backend connects to the
gripper. Isaac subscribes to measured ROS state and must not
open another Modbus session. Read-only shadowing sends no hardware command.
Hardware motion checks require explicit model confirmation and bounded-motion
arguments; see the verification guide before enabling them.
Conventional motion checks use 20 N for 2FG7, 40 N for 2FG14 and 10 N for
RG2/RG6 by default. For those models, `--effort` selects another supported
value up to the runner's 40 N limit. The RG2-FT check requires 3 N.

All drive, material, solver, object, runner, and runtime assumptions that
affect the result are recorded in its JSON report. Preserve the report
with the exact asset revision it exercised.
