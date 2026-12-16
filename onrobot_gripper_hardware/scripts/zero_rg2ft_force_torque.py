#!/usr/bin/python3
"""Make one explicit F/T zero request after fresh, idle RG2-FT feedback arrives."""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from onrobot_gripper_msgs.msg import Rg2FtState
from std_srvs.srv import Trigger


def ready(state, elapsed):
    """Require recent motion and both healthy F/T channels; not proximity."""
    if state is None or not 0 <= elapsed < 0.1:
        return False
    if not (state.connected and state.response_recent and state.mechanics_usable):
        return False
    if state.transport_fault or state.busy or state.grip_detected:
        return False
    if not math.isfinite(state.response_age_s) or not 0 <= state.response_age_s + elapsed < 0.5:
        return False
    for ft in (state.left_force_torque, state.right_force_torque):
        h = ft.health
        if not (h.observed and h.valid and h.usable and h.accepted_update_age_available):
            return False
        if not math.isfinite(h.accepted_update_age_s) or not 0 <= h.accepted_update_age_s + elapsed < 0.1:
            return False
    return True


def run(node, ready_timeout=10.0, result_timeout=10.0):
    sample = [None, 0.0]

    def receive(message):
        sample[:] = [message, time.monotonic()]

    subscription = node.create_subscription(Rg2FtState, 'rg2ft/state', receive, qos_profile_sensor_data)
    client = node.create_client(Trigger, 'rg2ft/zero_force_torque')
    deadline = time.monotonic() + ready_timeout
    node.get_logger().info('F/T zero requested at startup. Keep the gripper stationary and unloaded.')
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            if client.service_is_ready() and ready(sample[0], time.monotonic() - sample[1]):
                break
        else:
            node.get_logger().error('F/T zero was not sent: no fresh idle gripper with healthy F/T channels.')
            return 1
        # Exactly one call. Rejection, timeout and shutdown never repeat a zero.
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + result_timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        if not future.done():
            client.remove_pending_request(future)
            node.get_logger().error('F/T zero result was not confirmed. No automatic retry.')
            return 1
        response = future.result()
        if not response.success:
            node.get_logger().error('F/T zero failed: ' + response.message)
            return 1
        node.get_logger().info('F/T zero confirmed: ' + response.message)
        return 0
    finally:
        node.destroy_subscription(subscription)
        node.destroy_client(client)


def main():
    rclpy.init()
    node = Node('zero_rg2ft_force_torque')
    try:
        return run(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
