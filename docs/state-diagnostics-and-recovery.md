# State, diagnostics, and recovery

The parallel- and three-finger gripper launches publish:

- `/joint_states` for visualization and other ROS applications;
- `/gripper_state_broadcaster/state` for aperture, mechanism, connection,
  validity, safety, and fault state; and
- `/diagnostics`, or the namespace-resolved configured `diagnostics_topic`,
  for standard ROS diagnostics.

| Diagnostic group | Examples |
|---|---|
| Identity | Model, device profile, finger profile, firmware when available |
| Connection and sample age | Connection state, sample age, sample sequence |
| Fault and safety | Fault source/code/message and valid RG safety state |
| Health | Successful/failed cycles, missed deadlines, watchdog stops, reconnects |
| Device telemetry | Supported model-specific values with units in their keys |

Unsupported values are omitted from diagnostics. Check validity flags in the
typed state message before using its values. 2FG force feedback is signed in
newtons: closing contact is negative and opening contact is positive. RG2
and RG6 report commanded force. RG2-FT estimates closing force from the
usable fingertips; compression is positive. The 3FG force setting is a
percentage, not a force measurement.

Measurements have independent validity fields. A numeric value whose validity
field is false is a placeholder, not a measurement. In particular,
`safety_status_valid=false` does not mean an RG safety switch is clear.

## Command timeouts

A command watchdog requests Stop when commands stop arriving on time. The
realtime controller, Tool API session and Isaac bridge check different parts
of that path. Their counters are separate:

| Diagnostic status | Counter | What it counts |
|---|---|---|
| Name ending in `/command_watchdog` | `controller_watchdog_stops` | The ROS realtime controller expired a command because its source timestamp was old or no new command arrived within its timeout. |
| Name ending in `/command_watchdog` | `backend_watchdog_stops` | The backend counter copied during the controller update. This has the same meaning as `RealtimeState.watchdog_stops`. |
| Name ending in `/bridge_watchdog` | `bridge_watchdog_stops` | The Isaac bridge expired its velocity stream or command heartbeat. |

These statuses use the namespace's `diagnostics` topic. The realtime controller
also accepts `diagnostics_topic` and `diagnostic_rate`, which defaults to 1 Hz.
Isaac publishes its status at 1 Hz, including while simulation time is paused.
The existing `watchdog_stops` fields in typed gripper state remain backend
counters. On real hardware they come from the Tool API session.

Each counter counts a timeout once, even if Stop needs to be retried. The last
reason is retained as history; check the diagnostic status for the current
condition. Controller counts last until reconfiguration, and bridge counts
last until the bridge is recreated. They count Stop requests, not measured
standstill. Do not add counters from different layers to estimate incidents.
Use their reasons and update ages to find which part stopped receiving updates.

## Recovering a connection

Check the reported fault when a connection fails. A latched fault remains
active until recovery succeeds. The 2FG/RG launch provides the recovery service
below. The 3FG evaluation launch does not provide this service.

These interfaces supplement the installation's safety system. They are not
safety-rated stopping or monitoring functions.

### Request recovery

For RG grippers, recovery is rejected while a safety switch remains pushed or
a safety DC error is reported. Clear the work area before releasing a switch.
For a safety DC error, make the equipment safe before powering the gripper
off and on.

The service accepts a request only when all these conditions hold:

- The recovery controller is active.
- The device state is available and reports a fault.
- For RG grippers, the safety state permits recovery.
- No previous recovery request is still unresolved.

When these conditions hold, request recovery:

```bash
ros2 service call /recovery_controller/recover std_srvs/srv/Trigger '{}'
```

### Check the result

A successful service response means **recovery is queued**, not complete.
It does not confirm that the hardware accepted the request.

Check `/recovery_controller/state` for the matching request's result:

```bash
ros2 topic echo /recovery_controller/state
```

Check `observation_valid` before using the values. Match the request's sequence;
reconnect and health counters do not establish its result. Missing status updates
or a client timeout do not cancel an operation.

| Field | Meaning |
|---|---|
| `admission_sequence`, `admission` | The backend's acceptance or rejection of a request. |
| `active_sequence` | An operation in progress. |
| `result_sequence`, `result`, `result_code` | The last completed operation and its outcome. Match its sequence to the request. |

`result` is `1` for succeeded, `2` for failed, or `3` for aborted during shutdown.
`0` means no terminal result. Use the semantic state and `/diagnostics` for the
device's current condition.

After recovery succeeds, the device is ready for new commands. It does not repeat
the previous motion. A backend rejection is not reported as recovery completion
and is not retried automatically. A failed recovery leaves the device faulted.
Check its current state, address the reported cause, then submit a fresh request
if it is still faulted.

### Requests that are still in progress

If RG safety state changes before the controller passes the request to the
backend, `cancelled_sequence` identifies the cancelled request. Make the work
area safe and submit a new request. Once a request has reached the backend,
only the backend can report its outcome.

The controller retains a queued request if its command interface is temporarily
unavailable. Deactivation does not discard an unresolved request, and cleanup
or unload is refused until that request has a final result. Reactivate
the controller to resume observation. Calls made while it is inactive are
rejected, and a completed request is not replayed after unload/reload.

### Fake and Isaac backends

Fake and Isaac recovery clears the simulated fault and holds position without
repeating earlier motion. Isaac requires current, usable feedback when it
processes the request. Simulation does not model physical RG
safety switches or prove that a physical gripper has stopped. Recovery requires
synchronous hardware and controller updates; asynchronous mode is rejected.

For the validity and identity fields and a live read example, see the
[message package](../onrobot_gripper_msgs/README.md#diagnostics). For a bug report,
[record raw diagnostics](../onrobot_gripper_bringup/doc/REPORTING_ISSUES.md)
instead of using the state-only replay recorder.
