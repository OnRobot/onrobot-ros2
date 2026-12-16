"""Publish Isaac command-timeout history on the standard ROS diagnostics topic."""
import math


class BridgeWatchdogDiagnostics:
    """Read a bridge-owned snapshot on its single-threaded ROS executor."""

    def __init__(self, node, snapshot, timeout, *, topic='diagnostics', name=None):
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
        from rclpy.clock import Clock, ClockType
        self.node, self.snapshot, self.timeout = node, snapshot, timeout
        self._closing = False
        self.Array, self.Status, self.Value = DiagnosticArray, DiagnosticStatus, KeyValue
        self.name = name or node.get_fully_qualified_name() + '/bridge_watchdog'
        self.publisher = node.create_publisher(DiagnosticArray, topic, 10)
        # A paused simulation must not pause health reporting.
        try:
            self.timer = node.create_timer(1., self.publish, clock=Clock(clock_type=ClockType.STEADY_TIME))
        except Exception:
            node.destroy_publisher(self.publisher)
            raise

    def publish(self):
        if self._closing:
            return
        values = self.snapshot()
        age = values['bridge_update_age_s']
        status = self.Status(name=self.name, hardware_id='Isaac Sim')
        if values['faulted']:
            status.level, status.message = self.Status.ERROR, values['reason']
        elif age is None or not math.isfinite(age) or age > self.timeout:
            status.level, status.message = self.Status.STALE, 'Waiting for a current bridge update'
        elif values['watchdog_active']:
            status.level, status.message = self.Status.WARN, values['last_watchdog_reason']
        else:
            status.level, status.message = self.Status.OK, 'Bridge updating'
        status.values = [self.Value(key=key, value=str(value) if value is not None else 'N/A')
                         for key, value in values.items()]
        message = self.Array()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.status = [status]
        self.publisher.publish(message)

    def close(self):
        self._closing = True
        errors = []
        for name, release in (('timer', self.node.destroy_timer),
                              ('publisher', self.node.destroy_publisher)):
            item = getattr(self, name)
            if item is not None:
                try:
                    release(item)
                    setattr(self, name, None)
                except Exception as error:
                    errors.append(f'{name}: {error}')
        if errors:
            raise RuntimeError('; '.join(errors))
