# Read HEX force and torque

This evaluation package reads a HEX E/H sensor through Compute Box TCP. It
publishes force in N and torque in Nm without changing the device axes or signs.
It works without a gripper controller, robot description or RViz.

Use Ubuntu 24.04, ROS 2 Jazzy and matching OnRobot Tool API 1.3.0 runtime and
development packages containing `HexSensor`. Physical accuracy, E/H identity
and the mounting transform must be checked for your installation. This package
does not provide a calibrated sensor frame, a URDF or simulated measurements.
The separate [HEX description](https://github.com/OnRobot/onrobot-ros2/blob/main/onrobot_hex/README.md) supplies rigid geometry
and a provisional sensing frame. Do not connect that frame to device readings
until the axes and signs are verified for your installation.

## Start reading

Build `onrobot_hex_sensor` in your ROS workspace and source its install setup.
Run only one collector for the sensor. The launch does not zero it or change
its filter or acquisition settings.

```bash
ros2 launch onrobot_hex_sensor collect.launch.py \
  host:=192.168.1.1 namespace:=tool variant:=E frame_id:=hex_sensor
```

`variant` is installation metadata, not a detected product variant. Set it to
`E`, `H` or `unspecified`. `frame_id` labels the existing device axes. This
package does not publish a transform or move the wrench to another origin.

```bash
ros2 topic echo /tool/hex_sensor/wrench geometry_msgs/msg/WrenchStamped \
  --qos-reliability best_effort
ros2 topic echo /tool/diagnostics diagnostic_msgs/msg/DiagnosticArray
```

Wrench output uses sensor-data QoS. Diagnostics use reliable QoS. Topics and
services follow the node namespace and name. Diagnostics continue during a
blocked device read. A reported warning, stale reading or connection failure
stops wrench output. It does not publish zeros or repeat an old value with a
new timestamp. Each timestamp is the ROS time when the collector processes the
response, not the sensor's acquisition time. It is retained if publication is
delayed. Consumers must also time out when
messages stop arriving; a `WrenchStamped` has no validity flag.

The collector requires healthy advancing samples. Counter decreases, including
rollover, require a new baseline before output resumes. Polling defaults to
10 ms; this is not a guarantee of a 100 Hz sensor acquisition rate.

## Reconnect

The Compute Box can switch off HEX power after inactivity. Modbus readings do
not reliably prevent this. If its webclient reports that tool power is off,
check that powering the HEX and its attached tools is safe, then use **POWER ON**
in the webclient. The collector does not change the inactivity timer or tool power.

After a connection or operation failure, the collector waits for an explicit
request. It never retries commands or reconnects automatically.

```bash
ros2 service call /tool/hex_sensor/reconnect std_srvs/srv/Trigger '{}'
```

Successful reconnection means the device was identified. Wait for healthy
advancing readings before using the wrench. Reconnection does not confirm an
uncertain zeroing result and does not change the bias.

## Zero or remove the bias

These services are disabled by default. To enable them, restart the launch with
`enable_sensor_settings:=true`. Keep the sensor unloaded and stationary
throughout either operation. Check your installation before changing the force
reference.

Choose one of these alternatives. Do not run both automatically.

```bash
ros2 service call /tool/hex_sensor/zero_force_torque std_srvs/srv/Trigger '{}'
```

```bash
ros2 service call /tool/hex_sensor/unzero_force_torque std_srvs/srv/Trigger '{}'
```

Each makes at most one settings write. Wrench output stops while the operation
is checked. Success means bias readback and sample-progress checks passed,
not that offset accuracy was measured. In particular, repeating an already
enabled zero cannot prove that a new offset was applied.

After an uncertain result, reconnect and explicitly choose zero or unzero.
If the process stopped during an operation, restart with
`require_bias_confirmation:=true`. This prevents wrench output until an explicit
bias operation passes its checks. The flag is not saved across process restarts.
Do not treat restarting the collector as confirmation of an earlier request.

## Parameters and composition

Parameters are fixed at startup. Restart to change them.

| Parameter | Default | Meaning |
|---|---|---|
| `host`, `port` | Required, `502` | Explicit IPv4 address and TCP port. |
| `variant` | `unspecified` | Configured `E` or `H`, not detected identity. |
| `frame_id` | `hex_sensor` | Frame of the unchanged device-axis readings. |
| `poll_period_ms`, `publish_period_ms` | `10`, `10` | Worker polling and publication periods, 1-1000 ms. |
| `freshness_timeout_ms` | `100` | Maximum observation age, 2-1000 ms. Must exceed both periods. |
| `connect_timeout_ms` | `1000` | Connection timeout, 1-5000 ms. |
| `read_timeout_ms` | `100` | Timeout for one read or write, 1-1000 ms. |
| `enable_sensor_settings` | `false` | Allow explicit zero/unzero requests. |
| `require_bias_confirmation` | `false` | Withhold the wrench until an explicit bias operation passes. |

The composable node is `onrobot_hex_sensor::HexSensorNode` in package
`onrobot_hex_sensor`. It accepts the same parameters as the standalone node.
Device I/O runs on one worker, separate from the ROS executor. Component unload
and process shutdown wait for an in-flight operation's bounded timeout. They
do not undo a bias operation or send another settings command. Unloading from a
single-threaded container delays its other callbacks during that wait. Use the
standalone node or a separate executor when those callbacks must keep running.
