#!/usr/bin/env python3
"""Publish the Isaac HEX test load on the ROS HEX collector's wrench topic."""
from contextlib import contextmanager
import sys


class HexWrenchPublisher:
    def __init__(self, node, frame_id='hex_sensing'):
        from geometry_msgs.msg import WrenchStamped
        from rclpy.qos import qos_profile_sensor_data
        if not frame_id or frame_id.startswith('/') or any(c.isspace() for c in frame_id):
            raise ValueError('Specify a nonempty relative sensing frame name without spaces')
        self._type = WrenchStamped
        self._frame = frame_id
        self._pub = node.create_publisher(WrenchStamped, '~/wrench', qos_profile_sensor_data)

    def publish(self, sample):
        msg = self._type()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(round(sample.time_s * 1e9), 10**9)
        msg.header.frame_id = self._frame
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = sample.force_n
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = sample.torque_nm
        self._pub.publish(msg)


@contextmanager
def ros_output(app, args):
    from isaac_runtime_compat import enable_extension
    enable_extension('isaacsim.ros2.bridge')
    app.update()
    with ros_publisher(args) as publish:
        yield publish


@contextmanager
def ros_publisher(args, *, context=None):
    import rclpy
    from rclpy.context import Context
    owns_context = context is None
    if owns_context:
        context = Context()
        context.init(args=[])
    try:
        node = rclpy.create_node('hex_sensor', namespace=args.namespace, context=context)
        try:
            yield HexWrenchPublisher(node, args.frame_id).publish
        finally:
            node.destroy_node()
    finally:
        if owns_context:
            context.shutdown()


def main():
    from isaac_model_contract import asset_repository_root
    tools = asset_repository_root() / 'tools'
    if not (tools/'show_hex_wrench.py').is_file() or not (tools/'hex_wrench.py').is_file():
        raise SystemExit('Install matching Isaac assets with the HEX wrench example, then rebuild onrobot_gripper_isaac.')
    sys.path.insert(0, str(tools))
    from show_hex_wrench import arguments, run_application
    parser = arguments()
    parser.add_argument('--namespace', default='', help='ROS namespace for the hex_sensor node')
    parser.add_argument('--frame-id', default='hex_sensing', help='Name of the same model frame in your TF tree')
    run_application(parser.parse_args(), open_output=ros_output)


if __name__ == '__main__':
    main()
