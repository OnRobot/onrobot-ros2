# Connect to and move an OnRobot gripper

Open and close a 2FG7, 2FG14, RG2, RG6 or RG2-FT in RViz. Start with
unloaded fake motion. You do not need a gripper, a Compute Box or Isaac Sim.

You need:

- Ubuntu 24.04 on amd64, with ROS 2 Jazzy and this repository in a workspace.
- The matching Tool API runtime and development packages.

[Install and build](#2-install-the-tool-api-and-build-the-workspace), then
[start the showcase](#3-start-the-showcase). If you already built and sourced
the release workspace, go straight to the showcase.
For hardware, first [prepare safely](#1-prepare-safely) and find the device's
TCP address and port or its supported USB/RS-485 device path. RG2-FT uses TCP.
See [supported and evaluation models](docs/supported-devices.md) for other tools,
including the 3FG diameter-control examples.

## 1. Prepare safely

Mount or place the gripper securely. Clear the complete finger travel and keep
an independent means of removing power available. Only one Modbus client may
control the gripper. A software Stop or communication watchdog is not a
safety-rated emergency stop.

The showcase's `fingertip_position:=auto` setting selects the package reference
configuration: position 2 for 3FG15 and position 3 for 3FG25. If fingertips
have been remounted, provide their physical position
(`1`, `2`, or `3`). Bringup rejects a mismatch instead of moving with incorrect
diameter limits or visualization.

## 2. Install the Tool API and build the workspace

Download the matching packages from [OnRobot Tool API releases](https://github.com/OnRobot/onrobot-tool-api/releases). The runtime package contains the shared library. The development package
contains the public headers and CMake configuration needed to build the ROS
hardware plugin.

The two packages must have the same version and architecture. For a fully offline
installation, their declared dependencies must already be installed. From the
directory containing only the two `.deb` files, run:

```bash
sudo apt install \
  ./libonrobot-tool-api1_*_amd64.deb \
  ./libonrobot-tool-api-dev_*_amd64.deb
```

Do not continue unless both local packages install successfully.

Clone the matching Isaac Sim repository and fetch its Git LFS assets. See the [Isaac asset dependency](onrobot_gripper_isaac/README.md#asset-dependency).

If dependencies were supplied as an offline overlay, source that overlay before
building. Do not run `rosdep install` in an offline environment unless its
dependency bundle is already available.

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
```

If dependencies are not already provisioned, install them:

```bash
rosdep install --from-paths src/onrobot-ros2 --ignore-src -r -y \
  --skip-keys onrobot_tool_api
```

With the required dependencies available, build and source the workspace:

```bash
colcon build --base-paths src/onrobot-ros2 --packages-up-to onrobot_ros2 \
  --symlink-install --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

The skipped key is the Tool API installed in the previous step. It is not
downloaded through rosdep.

Developers with the full checkout can enable tests with `-DBUILD_TESTING=ON`.

## 3. Start the showcase

Choose one launch model: `2fg7`, `2fg14`, `rg2`, `rg6` or `rg2ft` (RG2-FT).
In a terminal with the workspace sourced, set `MODEL` to that value:

```bash
MODEL=2fg7
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:="$MODEL" backend:=fake control:=conventional start_rviz:=true
```

When the panel reports live state, click **Open** and wait for the goal to
finish. Click **Close**, wait, then click **Open** again. Both fingers should
move together. The reported opening should decrease, then increase. The fake
backend tests commands and motion feedback, not grip force or contact. For
RG2-FT it does not generate fingertip or IMU readings either.
Use `Ctrl+C` to stop this launch. You can finish here without connecting hardware.

The Compute Box default TCP address is `192.168.1.1`, port `502`. Configure
your computer's Ethernet interface on the same subnet, with a different unused
address. If the Compute Box address was changed, use its configured address.
Replace `2fg7` with the model physically connected to that Compute Box:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=real host:=192.168.1.1 port:=502 \
  control:=conventional start_rviz:=true
```

RViz opens with the control panel selected by `control`. No manual panel setup
is required.

Choose the `model` value for your showcase:

| Model | Conventional RViz control | Realtime RViz control |
|---|---|---|
| `2fg7`, `2fg14` | Open, Close, target aperture; configured internal or external grip | Position, velocity and external closing-force approaches on compatible hardware |
| `rg2` | Open, Close, target aperture | Position and mechanism-angular velocity |
| `rg6` | Open, Close, target aperture | Position and mechanism-angular velocity |
| `rg2ft` | Open, Close, target fingertip opening | Position, mechanism angular velocity and closing force after contact on hardware or Isaac |
| `3fg15`, `3fg25` (evaluation only) | External/internal Move and Grip, force percentage, Stop | Not implemented |
| `vg10`, `vgc10` | Grip, Idle and Release (evaluation only) | Not implemented |

VGP20 and HEX have separate launches. See [evaluation tools](docs/supported-devices.md#evaluation-only)
for their entry points.

For a three-finger gripper, include its actual fingertip position:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=3fg25 host:=192.168.1.1 port:=502 \
  fingertip_position:=3 start_rviz:=true
```

Provide the gripper's actual TCP port, normally `502`.

For a direct USB/RS-485 connection, select RTU and provide the actual serial
device path. OnRobot RTU framing is fixed at 8E1 and the supported baud rates
are `115200` and `1000000`; `slave_id` is `65` for a single gripper and `66` or
`67` for the primary or secondary mounting position. The TCP `host` and `port`
are ignored in RTU mode.

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=real transport:=rtu \
  serial_device:=/dev/ttyUSB0 \
  baud_rate:=1000000 rtu_parity:=even slave_id:=65 start_rviz:=true
```

The example uses `/dev/ttyUSB0`; check that it is the intended adapter. For a
persistent selection after reconnects, use its actual `/dev/serial/by-id/` path.
Use a device path that exists on the target computer and ensure the user
running ROS can open it. Only one Modbus master should use the bus at a time.
For permissions, USB latency and realtime setup, follow the
[USB / Modbus RTU guide](onrobot_gripper_bringup/doc/USB_RTU.md).

## 4. Open or close the gripper

Wait until the RViz panel reports a connected/live state and enables its
buttons. Do not press a motion button while it still says that limits or state
are unavailable.

For 2FG7, 2FG14, RG2, RG6 and RG2-FT:

1. Click **Open** to command the live maximum aperture.
2. Click **Close** to command the live minimum aperture.
3. Use **Send target** for an intermediate aperture.

For 2FG conventional control, the panel starts with the firmware-supported
minimum nonzero force: 20 N for 2FG7 and 40 N for 2FG14. The live maximum is
device- and power-dependent. When supported by the selected backend, choose a
maximum aperture speed in m/s before clicking Open, Close or Send target. See the
[conventional speed panel guide](docs/realtime-control.md#conventional-2fg-speed-panel).

For 3FG15 and 3FG25:

1. Select **External grip** or **Internal grip**, then choose the target diameter
   and force percentage.
2. Use **Move to target** to position the fingers, or **Grip** to grip in the
   selected direction. **Open / Maximum** and **Close / Minimum** are Move commands.
3. Use **Stop** to interrupt motion.

The [3FG Isaac backend](onrobot_gripper_isaac/README.md#3fg15-and-3fg25-unloaded-motion)
supports unloaded Move only; Grip and the force setting are disabled there.

See the [3FG control guide](onrobot_gripper_controllers/README.md#three-finger-conventional-control)
for command examples and feedback details.

The controls use limits reported by the connected device. They do not assume a
range from the model name. Custom fingers and fingertip mounting can change the
task-coordinate limits.

<a id="4a-optional-isaac-path"></a>

## 4a. Optional Isaac simulation

After the panel check, validate a standalone Isaac asset with [Run a first
gripper simulation](onrobot_gripper_isaac/doc/FIRST_ISAAC_SIMULATION.md). For
optional read-only or bounded HIL, use the [2FG7 HIL guide](onrobot_gripper_isaac/doc/RVIZ_ISAAC_2FG7_DEMO.md)
or [RG2 HIL guide](onrobot_gripper_isaac/doc/RG2_HIL_GUIDE.md). In shadow mode,
Isaac follows the real gripper's reported position. ROS keeps the only device
connection, and the shadow sends no commands to the hardware. Contact behavior
depends on the scene; these examples do not establish force accuracy or payload
capacity for other setups.

## 5. Use realtime position and velocity control

Stop the conventional launch first. Use TCP for RG2-FT; see its
[realtime setup](onrobot_rg2ft/README.md#control-the-gripper). For 2FG7,
2FG14, RG2 and RG6, this USB example requests **200 Hz at all three stages**:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=real transport:=rtu serial_device:=/dev/ttyUSB0 \
  baud_rate:=1000000 rtu_parity:=even slave_id:=65 \
  control:=realtime start_rviz:=true \
  realtime_update_rate_hz:=200 \
  controller_manager_update_rate_hz:=200 \
  state_publish_rate_hz:=200
```

Use `model:=2fg14`, `rg2`, or `rg6` as appropriate. First check serial
permissions and USB latency in the [USB / Modbus RTU guide](onrobot_gripper_bringup/doc/USB_RTU.md).

| Argument | Controls | Default without an override |
|---|---|---|
| `realtime_update_rate_hz` | Device command/feedback exchanges | `auto`: 50 Hz |
| `controller_manager_update_rate_hz` | ros2_control update loop | 100 Hz |
| `state_publish_rate_hz` | Typed and realtime state publication | 100 Hz |

Increasing only one rate does not increase the others. Publication can repeat
the latest device sample; check `sample_sequence`, `sample_age`, cycle duration
and missed-deadline/failure counters, not just `ros2 topic hz`. The requested
rate is not a hard-realtime guarantee. The 200 Hz example assumes a 1 Mbit/s
RTU connection with suitable USB latency; reduce rates if the workload cannot
sustain them.

For TCP, replace the RTU-specific arguments with `transport:=tcp
host:=192.168.1.1 port:=502`. Start with conservative rates on an unmeasured
network or VPN, then set all three explicitly after checking timing. For example:

```bash
ros2 launch onrobot_gripper_demos showcase.launch.py \
  model:=2fg7 backend:=real transport:=tcp host:=192.168.1.1 port:=502 \
  control:=realtime start_rviz:=true \
  realtime_update_rate_hz:=50 \
  controller_manager_update_rate_hz:=100 state_publish_rate_hz:=100
```

In the realtime panel:

1. Set a conservative maximum velocity.
2. Click **Open**, **Close**, or enter an aperture and click **Send target** for
   realtime position control.
3. Press the joystick and drag it toward **OPEN** or **CLOSE** for velocity
   control.
4. Keep holding it to stream the velocity command.
5. Release it to request Stop, or use **Center / stop** explicitly.

For 2FG, velocity is task-aperture velocity in m/s. For RG, velocity is the
finger-independent mechanism angular velocity in rad/s. The panel selects the
correct coordinate and sign for the model. The 2FG velocity setting also limits
the realtime position approach speed. RG position commands use the force limit
shown beside the target.

For RG, **task aperture** is the external distance between the configured
fingertip contact surfaces. The separate mechanism position is the measured
finger angle in radians. If the displayed aperture does not match the physical
contact-surface gap, verify the fingertip offset configured in the gripper; do
not compensate the value again in ROS.

Use firmware that supports the control mode you select. For RG2-FT, the
launch checks for fresh motion feedback. It cannot verify the force-control
firmware revision. See the [RG2-FT guide](onrobot_rg2ft/README.md) for the
tested firmware and how to check a grip.

For the 2FG signed force reading, closing is negative and opening is positive.
The RG2-FT panel shows **Closing force** as positive compression, averaged
over the usable fingertips.
A closing force target is positive. Conventional control also provides
Open, Close and Send target buttons. Do not add a finger offset to task feedback: task aperture
comes from the configured finger profile, while the separate mechanism
coordinate remains finger-independent. For closing-force grips on compatible
2FG devices, use the [force-approach controls](onrobot_gripper_rviz_plugins/README.md#2fg-closing-force-grip).
They provide explicit hold, release and Stop; validate the force and retention
for your fingers and workpiece before use.

For 2FG hardware, bringup writes `supply_power_w:=48` after every connection
and reconnect because the firmware setting is not retained across a power
cycle. This permits the documented force range. Use a lower value in the range
14-48 W when the installation requires it; use `supply_power_w:=0` only when
another setup tool manages that setting.

## 6. Stop and recover

On the shared conventional panel, click **Stop** to interrupt motion, even
after the action reports success. If the gripper holds a load, support it
first. Check for standstill; a Stop response is not a safety stop or proof
that the fingers have stopped. An action client can also cancel its active goal.

For realtime motion use **Center / stop** or the Stop service:

```bash
ros2 service call /realtime_controller/stop std_srvs/srv/Trigger '{}'
```

The service queues Stop. RViz waits for confirmation before enabling motion.
For another client, follow [Stop before starting another move](docs/reference/messages.md#stop-before-starting-another-move).

If a communication fault remains active, request a reconnect:

```bash
ros2 service call /recovery_controller/recover std_srvs/srv/Trigger '{}'
```

The recovery response only confirms that recovery was queued. Wait for the
state panel or `/diagnostics` to report a live connection before sending a new
command. Recovery does not replay an old motion command.

## 7. Troubleshooting

**The panel never becomes connected:** verify the model, IP, TCP port, power,
and that no other client owns the Modbus connection. Check controller state
with `ros2 control list_controllers` and device state on `/diagnostics`.

**Bringup rejects a 3FG:** confirm `fingertip_position` matches the physical
finger mounting. A mismatch intentionally fails before commands are accepted.

**Buttons remain disabled:** live state or live limits have not arrived. Do not
work around this by guessing endpoints; inspect `/gripper_state_broadcaster/state` and, for 3FG,
`/three_finger_limit_broadcaster/values`.

**The model does not move in RViz:** confirm `/joint_states` changes and that
RViz's fixed frame is `world`. The showcase starts the required robot-state
publisher and fixed transform.

**Realtime stops after commands cease:** this is expected watchdog behavior.
The panel refreshes a position command until the target is reached and a
velocity command only while its joystick is held.

**A connection fault remains active:** clear the workspace, call the recovery
service, and wait for live state. Restart bringup if identity validation or
recovery continues to fail.

**Unexpected force spikes, missing TF, or a frozen/crashed RViz:** Stop motion
and preserve the launch log. Follow [Record a useful bug report](onrobot_gripper_bringup/doc/REPORTING_ISSUES.md)
to capture raw and filtered feedback together. Do not repeat a loaded fault
until the fixture is safe; a screenshot alone cannot identify its trigger.

## Isaac Sim preview

The supplied 2FG7, 2FG14, RG2, and RG6 assets can use the same conventional and
realtime panels through `backend:=isaac`. Start with the concise
[first-simulation guide](onrobot_gripper_isaac/doc/FIRST_ISAAC_SIMULATION.md), then
use the [Isaac Sim verification guide](onrobot_gripper_isaac/doc/ISAAC_SIM_VERIFICATION.md)
for repeatable tests. Each test report records the model, asset files, runner,
configuration, and runtime version actually exercised. A passing report shows
that the documented scenario worked with those exact inputs; it does not make
the preview a force-accurate digital twin.
