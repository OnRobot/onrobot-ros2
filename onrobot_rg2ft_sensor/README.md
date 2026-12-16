# OnRobot RG2-FT sensor collector

Collect and record both force/torque sensors and both proximity sensors on
RG2-FT over TCP. Collection is read-only by default. Optional
services zero or remove force/torque bias. This standalone node needs no URDF,
controller manager, GUI or simulation. Motion, Stop, filter/offset writes and automatic
reconnection are not provided.

## Install and connect

Use Ubuntu 24.04 amd64, ROS 2 Jazzy and matching Tool API runtime/development
packages version 1.3.2 or newer. See the
[installation guide](https://github.com/OnRobot/onrobot-ros2/blob/main/docs/installation.md).

Stop other collectors, controllers and device clients using this gripper before
starting. Each collector opens one connection. Namespaces separate ROS topics;
they do not prevent two clients from using the same device. The collector never
sends Stop, including during shutdown, and cannot stop motion caused elsewhere.
Only single-device TCP identity is supported.

From a workspace containing this repository at `src/onrobot-ros2`, build only
the collector and its dependencies:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/onrobot-ros2 --packages-up-to onrobot_rg2ft_sensor \
  --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 launch onrobot_rg2ft_sensor collect.launch.py host:=192.168.1.1 namespace:=tool
```

```bash
ros2 topic echo --once --qos-reliability best_effort /tool/rg2ft_sensor/state
ros2 topic echo --once /tool/diagnostics
```

Once each healthy sensor has shown an update, its `health.usable` field should
be `true`. A problem with one sensor does not prevent the others from publishing.
The first response alone cannot establish freshness.

| Topic with `namespace:=tool` | Message type | Delivery |
|---|---|---|
| `/tool/rg2ft_sensor/state` | `onrobot_gripper_msgs/msg/Rg2FtState` | Best effort, volatile, keep last 5 |
| `/tool/rg2ft_sensor/left_force_torque` | `geometry_msgs/msg/WrenchStamped` | Best effort, volatile, keep last 5 |
| `/tool/rg2ft_sensor/right_force_torque` | `geometry_msgs/msg/WrenchStamped` | Best effort, volatile, keep last 5 |
| `/tool/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable, volatile, keep last 10, at 1 Hz |

The node publishes state on `~/state`, wrenches on `~/left_force_torque` and
`~/right_force_torque`, and diagnostics on the namespace-relative name
`diagnostics`. Replace `/tool` in the commands if you choose another namespace.

## Parameters and timing

All parameters are startup-only, including `use_sim_time`; runtime changes are
rejected. Launch accepts the following arguments, plus `namespace`:

| Parameter | Default | Allowed values |
|---|---|---|
| `host` | Required | Numeric unicast IPv4 address |
| `prefix` | Empty | Empty or `[A-Za-z_][A-Za-z0-9_]*`; match the description's prefix |
| `enable_sensor_settings` | `false` | Boolean; permit explicit zero/unzero service calls |
| `port` | 502 | 1-65535 |
| `poll_period_ms` | 10 | Integer 1-1000, less than freshness timeout |
| `publish_period_ms` | 10 | Integer 1-1000 |
| `freshness_timeout_ms` | 100 | Integer 1-1000 |
| `response_stale_timeout_ms` | 100 | Integer 1-60000 |
| `connect_timeout_ms` | 1000 | Integer 1-60000 |
| `read_timeout_ms` | 100 | Integer 1-60000 |

The default requested poll and publication rates are 100 Hz. Device response
time can lower the observation rate. Publishing continues while I/O stalls;
this does not make stored readings fresh. Configuration is checked before
connecting.

SDK timeouts limit response waits, not total connection setup, sending or OS
scheduling. Shutdown wakes the worker. Outside callbacks, the node waits for
the worker to finish its current synchronous operation and close the connection
without sending a command.
If shutdown does not finish, launch sends SIGTERM after 5 seconds and SIGKILL
after another 5 seconds. These limits terminate the process. They are not
hard realtime guarantees or device Stop commands.

## Explicit force/torque zeroing

Use an unloaded, stationary gripper and remain its only command owner. Software
checks cannot establish that an external load is absent. Zeroing while loaded
changes the measurement reference and can hide that load. Do not overwrite an
existing calibration unless you intend to replace it.

Enable the services at startup, then call them explicitly:

```bash
ros2 launch onrobot_rg2ft_sensor collect.launch.py host:=192.168.1.1 \
  namespace:=tool enable_sensor_settings:=true
```

```bash
ros2 service call /tool/rg2ft_sensor/zero_force_torque std_srvs/srv/Trigger '{}'
ros2 service call /tool/rg2ft_sensor/unzero_force_torque std_srvs/srv/Trigger '{}'
```

Both services are discoverable when disabled, but reject calls without additional
device I/O. The default remains `enable_sensor_settings:=false`. There are no
settings commands on startup, connection, restart or shutdown.

Only one request may be pending or running. Conflicting calls are rejected
immediately. Calls also require fresh healthy force/torque channels, recent
mechanical state, an idle device with no detected grip, and no collector fault.
The SDK checks its own preconditions before writing. Each admitted call uses
the collector's existing worker and connection. Repeating an explicit zero
after completion requests a new zero, even if bias is already enabled. Unzero
removes bias; it does not restore an earlier calibration.

### What success confirms

`success=true` means the SDK read back the requested left setting and then
received healthy, independent updates on both force/torque streams:

- Zero requires ten further updates on each stream after matching readback.
- Unzero requires one further update on each stream.

The right bias flag is unavailable, so success does not confirm that flag or
physical calibration accuracy. Published readings remain actual sensor values.

### Timeouts and uncertain results

The SDK uses a 2000 ms whole-operation deadline and a 500-transaction budget.
One in-flight response can extend the deadline by `read_timeout_ms`; OS
scheduling and sending are not hard realtime bounds. Response delivery also
waits for the next publication timer and ROS transport. A pending request first
waits for any normal poll already in flight, bounded by its response timeout.
A client timeout or
local cancellation cannot cancel an in-flight device operation. Its outcome
may be unknown: do not retry automatically.

Local admission failures report that no settings write was sent. Once the SDK
operation starts, an error can occur before or after its write. An unconfirmed
outcome latches a settings fault and closes the connection until explicit
restart. The collector never retries or rolls back the setting. Busy or sensor
health errors do not by themselves mean communication was lost. Check
`settings_enabled`, `settings_in_progress`, `settings_fault` and
`settings_outcome` in diagnostics before deciding what to do next.

### Readings during a settings operation

State and diagnostics continue publishing while the worker is occupied, with
increasing ages and unusable cached readings. Pending wrenches are discarded
when a request is admitted. Each channel needs new healthy forward updates
after the operation before it becomes usable or publishes another wrench.
Original receipt stamps and cumulative collector observation counts are retained;
SDK confirmation reads are not a lossless acquisition stream. On shutdown,
queued requests cannot start. A running call may finish within the SDK bound;
its ROS response may be dropped when the context closes.

To control RG2-FT or read its IMU, use
the [RG2-FT motion package](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md).

## Interpret readings

`Rg2FtState` keeps each sensor's reported signs and values. Readings can already
include device bias and filtering.

| Fields | Meaning | Check before use |
|---|---|---|
| `left_force_torque`, `right_force_torque` | Each contains x, y, z `force_n` in N and `torque_nm` in Nm | That channel's `health.usable` |
| `left_proximity`, `right_proximity` | Each contains `distance_m` in m | That channel's `health.usable` |
| `native_width_m` | Device-reported opening, in m | `mechanics_usable` |
| `busy`, `grip_detected` | Device-reported motion and grip flags | `mechanics_usable` |

RG2-FT reports the gap between the fitted fingertips. The collector applies no offset.

The standalone collector's mechanical readings have no separate update token. `mechanics_usable`
checks the connection and complete-response age, not sensor acquisition time.
Grip detection alone does not prove safe payload retention.

### Standard wrench topics and frames

Each wrench contains the force in N and torque in Nm reported by the Compute
Box, with the component order and signs unchanged. No scalar grip force is
derived. The left topic uses `<prefix>left_ft_sensor_link` (finger marked L);
the right topic uses `<prefix>right_ft_sensor_link` (finger marked R). See the
[RG2-FT description](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_rg2ft/README.md#geometry-and-planning-semantics).
Set the same `prefix` in `collect.launch.py`
and `onrobot_gripper_demos rg2ft_display.launch.py` or the robot macro. For example,
`namespace:=left_tool prefix:=left_` uses frames beginning with `left_`.
A ROS namespace alone does not prefix frame names.

Both frames follow the device axes at their respective black-band centres.
Use TF to express either wrench in robot coordinates. Recordings made with earlier ROS descriptions may
use `*_finger_tip_center_link` in the wrench headers. Those are CAD frame names,
not the axes of the recorded values. To process those recordings, use the
measurement frame for the topic's marked finger and the matching description.
Do not rotate the recorded components before applying that transform.

The collector needs no URDF and publishes no TF. The description supplies
reference origins and axes; publication does not add sensor calibration or an
accuracy claim. When expressing a wrench at another origin, apply the full
wrench transform: `F_target = R * F_sensor` and
`torque_target = R * torque_sensor + p cross F_target`, where `p` is the
vector from the target origin to the sensor origin in target coordinates.
Rotating both vectors alone omits the moment from the force's lever arm.
Use the appropriate robot pose for the receipt time when transforming.

### Wrench publication and timestamps

Each channel publishes only a newly accepted, usable, finite update, at most
once per publication cycle. If polling is faster than publication, only the
latest update may be published.
Initial readings, resets, faults and expired readings produce no wrench.
One channel can continue while the other stops. `WrenchStamped` has no validity
field: use the corresponding typed state's `health` for validity and age, and
apply a subscriber timeout when wrenches stop arriving. Silence does not mean
zero force. The typed state continues to retain invalid values for diagnosis;
its header's `frame_id` stays empty because it contains several sensor frames.

A wrench's `header.stamp` is the host ROS time when the collector received that
channel's accepted update, not a later response or publication time, and not
device acquisition time. Updates received while the ROS clock is zero are
omitted, even if the clock starts later. A paused nonzero ROS clock permits new
updates with identical stamps; clock jumps can make stamps nonmonotonic. These
clock changes do not refresh steady-clock ages or cause cached wrenches to be
republished. The collector does not publish `Range`, IMU or inferred velocity;
proximity range/FOV remain unknown.

### Validity and age

Check each sensor separately. At publication, `health.usable` requires all of
the following:

- healthy sensor status;
- freshness when the SDK received the data (`fresh_at_receipt`);
- a recent accepted update and a recent complete response; and
- no connection fault.

A warning can coexist with usable data. Initial, reset and observation-gap
states require a later accepted update; a small age alone cannot make them
usable. Invalid values remain available for diagnosis. Before the first
response, values and ages are NaN and availability flags are false. Zero
status, token or boolean placeholders are not observations when `observed` or
`response_available` is false.

A saved message's flags and ages do not change by themselves. Also check how
long your application has held the message and whether new messages still
arrive. A previously usable reading must not remain usable indefinitely after
the publisher or connection stops.

The typed state's `header.stamp` is ROS publication time. `received_time` captures the ROS clock
at successful response completion and remains unchanged on republication.
Neither is device acquisition time. A zero ROS clock is explicitly marked
unavailable. All ages use the host steady clock and continue increasing if ROS
time pauses or jumps. Age availability flags distinguish absent tracking
history from a valid age of zero.

### Observation counters

These counters describe what the collector observed, not every measurement
made by the device:

| Field | What it identifies or counts |
|---|---|
| `capture_id` | One process run, not a device serial number |
| `response_sequence` | Successful responses |
| `publication_sequence` | State publications |
| `observed_accepted_update_count` | Healthy forward observations for one channel, not the numeric token increment |

Each publication contains the latest available response. Intermediate
observations can be omitted from publications, but the cumulative update
counts still include them. Sensors need not have acquired their values at
the same time.

## Record and replay

Use standard rosbag2 in another terminal with the same installation sourced.
Choose a new output directory. rosbag2 refuses an existing output directory.
Record the resolved state, wrench and diagnostics topics:

```bash
ros2 bag record --storage mcap --output rg2ft_capture \
  /tool/rg2ft_sensor/state \
  /tool/rg2ft_sensor/left_force_torque /tool/rg2ft_sensor/right_force_torque \
  /tool/diagnostics
```

rosbag2 adapts to the offered QoS. State and diagnostics contain capture ID,
SDK build identity, collector/messages versions and configured timings.
Diagnostics include both wrench frame IDs and report firmware and physical
identity as unknown. State-only recordings remain supported; include the typed
state when recording wrenches to retain channel health and age information.

Stop recording with Ctrl+C. Inspect and replay without a connected collector
publishing the same topics:

```bash
ros2 bag info rg2ft_capture
ros2 bag play rg2ft_capture
```

Replay preserves recorded payload timestamps, wrench frames and values,
identities and validity. It does
not recompute the collector's ages for the replay clock or open a device
connection. Consumers needing present-time freshness must distinguish replay
from live data.

## Faults and restart

Connection, identity or read errors latch a transport fault until process restart.
Unconfirmed settings operations latch a separate settings fault, shown in
diagnostics, and close the connection deliberately.
Cached readings remain published with increasing ages and `usable=false`.
Per-channel sensor faults leave other channels updating. Diagnostics distinguish
no sample, stale data, sensor fault, warning and connection fault, using
sanitized descriptions. Check the connection and the affected channel, stop the
collector, then restart it explicitly. Restart creates a new capture ID and
requires fresh sensor observations. It never reconnects, changes settings or
zeros sensors automatically.
