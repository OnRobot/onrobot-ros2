#!/usr/bin/python3
"""Show individual fingertip forces as arrows. Never command the gripper."""
import math
import time

import rclpy
from geometry_msgs.msg import Point, WrenchStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray


LIFETIME_NS = 150_000_000


class WrenchMarkers(Node):
    def __init__(self):
        super().__init__('rg2ft_wrench_markers')
        self.publisher = self.create_publisher(MarkerArray, 'rg2ft/force_markers', 5)
        self.last = [None, None]
        self.readings = [None, None]
        self.subscriptions_ = [self.create_subscription(
            WrenchStamped, f'rg2ft/{side}_force_torque',
            lambda msg, index=index: self.receive(index, msg), qos_profile_sensor_data)
            for index, side in enumerate(('left', 'right'))]
        # A wall timer still clears arrows if rosbag playback is paused.
        from rclpy.clock import Clock, ClockType
        self.timer = self.create_timer(0.05, self.expire, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive(self, index, msg):
        identity = (msg.header.frame_id, msg.header.stamp.sec, msg.header.stamp.nanosec)
        if identity == self.last[index]:
            return
        self.last[index] = identity
        now = time.monotonic_ns()
        values = (msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z)
        if not msg.header.frame_id or not all(math.isfinite(value) for value in values):
            self.readings[index] = None
        else:
            self.readings[index] = (now + LIFETIME_NS, msg.header.frame_id, values)
        self.publish_snapshot(now)

    def publish_snapshot(self, now):
        # RViz may process only the last array in a burst. Include both IDs
        # without extending either reading's lifetime when the other updates.
        markers = []
        for index, reading in enumerate(self.readings):
            if reading is None or reading[0] <= now:
                self.readings[index] = None
                markers.append(Marker(ns='fingertip_force', id=index, action=Marker.DELETE))
            else:
                deadline, frame, values = reading
                markers.append(self.arrow(index, frame, values, deadline - now))
        self.publisher.publish(MarkerArray(markers=markers))

    @staticmethod
    def arrow(index, frame, values, remaining_ns):
        marker = Marker()
        marker.header.frame_id = frame
        # Show the vector at the current fingertip pose, including during replay.
        marker.ns = 'fingertip_force'
        marker.id = index
        marker.type = Marker.ARROW
        marker.pose.orientation.w = 1.0
        marker.points = [Point(), Point(x=values[0] * 0.003,
                                      y=values[1] * 0.003, z=values[2] * 0.003)]
        marker.scale.x, marker.scale.y, marker.scale.z = 0.002, 0.004, 0.006
        marker.color.r, marker.color.g, marker.color.b = ((0.29, 0.62, 0.86) if index == 0 else (0.94, 0.64, 0.23))
        marker.color.a = 1.0
        marker.lifetime.nanosec = remaining_ns
        return marker

    def expire(self):
        now = time.monotonic_ns()
        if any(reading is not None and reading[0] <= now for reading in self.readings):
            self.publish_snapshot(now)


def main():
    rclpy.init()
    node = WrenchMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
