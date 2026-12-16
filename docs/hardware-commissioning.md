# Commission a physical gripper

Before motion, secure the gripper and workpiece, clear the full travel and
provide an independent stop. Confirm the model, firmware, physical finger
mounting and connection. Software Stop and watchdogs are not safety-rated.

1. Complete [installation](installation.md) and the fake-backend check.
2. Stop other showcases or Modbus clients. Use one connection to control the device.
3. Start the [TCP or RTU showcase](../GETTING_STARTED.md#3-start-the-showcase).
   The Compute Box default is `192.168.1.1:502`. USB examples use `/dev/ttyUSB0`;
   verify the actual adapter and follow the [USB guide](../onrobot_gripper_bringup/doc/USB_RTU.md).
4. Observe state before commanding anything:

```bash
ros2 control list_controllers
ros2 topic echo --once --qos-reliability best_effort /gripper_state_broadcaster/state
ros2 topic echo --once /diagnostics
```

Confirm live, valid measurements and limits. Add the gripper namespace to topic
names if configured. A configured firmware label is not proof of the connected
firmware; use the reported identity and capability state.

3FG15 and 3FG25 control is for evaluation only. Set `fingertip` and
`fingertip_position` to match the fitted hardware. For all models, check that
the reported task limits and contact-surface gap match your fingers.

Before selecting a finger assembly, read
[Configure mounted fingers](../onrobot_gripper_description/doc/tool_configuration.md).
Supported configured real launches compare the requested settings with the
device settings. The default `configuration_mismatch_policy:=update` can change
settings while idle and unloaded. Use `reject` to reject a mismatch without
writing settings. Software cannot confirm which fingers are physically fitted.

Choose a conservative intermediate target first while observing the tool
directly. Try the endpoints only after confirming the travel is clear. If motion
or feedback differs from expectations, stop and investigate before retrying.
Follow [state and recovery](state-diagnostics-and-recovery.md) if a fault remains active.
