#!/usr/bin/python3
# SPDX-License-Identifier: BSD-3-Clause
"""Show RG2-FT roll and pitch relative to gravity, without a heading estimate."""
import math
import time
from collections import deque
from copy import deepcopy

import rclpy
from geometry_msgs.msg import TransformStamped
from onrobot_gripper_msgs.msg import Rg2FtImuState
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


def normalized(q):
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise ValueError('Tilt quaternion must contain four finite values')
    norm = math.sqrt(sum(v*v for v in q))
    if not 0.9 < norm < 1.1:
        raise ValueError('Tilt quaternion is not normalized')
    return tuple(v/norm for v in q)


def multiply(a, b):
    w, x, y, z = a
    v, i, j, k = b
    return (w*v-x*i-y*j-z*k, w*i+x*v+y*k-z*j,
            w*j-x*k+y*v+z*i, w*k+x*j-y*i+z*v)


def conjugate(q):
    return (q[0], -q[1], -q[2], -q[3])


def up_in_base(q):
    """World up expressed in base_link, without an assumed compass heading."""
    w, x, y, z = q
    # R(q).T * world_up, then the fixed tilt-to-base rotation. Device tilt
    # reverses the sensor's X/Y signs; the sensor mount also rotates its axes.
    return (-2*(x*z-w*y), 1-2*(x*x+y*y), 2*(y*z+w*x))


def shortest_rotation(source, target):
    """Align two unit vectors without adding a rotation about their direction."""
    def cross(a, b):
        return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2],
                a[0]*b[1]-a[1]*b[0])

    dot = max(-1.0, min(1.0, sum(a*b for a, b in zip(source, target))))
    if dot < -1.0+1e-10:
        # Opposite vectors do not determine a unique rotation axis. Choose a
        # stable perpendicular axis rather than divide by a zero quaternion.
        basis = [0.0, 0.0, 0.0]
        basis[min(range(3), key=lambda i: abs(source[i]))] = 1.0
        q = (0.0, *cross(source, basis))
    else:
        q = (1.0+dot, *cross(source, target))
    norm = math.sqrt(sum(v*v for v in q))
    return tuple(v/norm for v in q)


def relative_orientation(current, reference):
    """Convert device tilt to a base pose relative to the reference; wxyz."""
    current, reference = normalized(current), normalized(reference)
    # Use gravity direction, not Euler yaw subtraction. The latter produces
    # spurious heading near a sideways pose even when device yaw is zero.
    return shortest_rotation(up_in_base(current), up_in_base(reference))


def gravity_orientation(current):
    """Return base_link roll/pitch with world +Z up and heading fixed at zero."""
    up = up_in_base(normalized(current))
    horizontal = math.hypot(up[1], up[2])
    roll = math.atan2(up[1], up[2]) if horizontal > 1e-10 else 0.
    pitch = math.atan2(-up[0], horizontal)
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    # Unlike a shortest rotation from world up, this stays consistent near
    # an upside-down pose instead of selecting an axis from tiny sensor noise.
    return (cr*cp, sr*cp, cr*sp, -sr*sp)


class ImuGripperPose(Node):
    def __init__(self, **kwargs):
        super().__init__('imu_gripper_pose', **kwargs)
        self.parent = self.declare_parameter('parent_frame', 'world').value
        self.child = self.declare_parameter('base_frame', 'base_link').value
        self.ignore_yaw = self.declare_parameter('ignore_yaw', True).value
        self.timeout = self.declare_parameter('timeout_s', 0.5).value
        if self.ignore_yaw is not True or not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('RG2-FT supplies tilt only: ignore_yaw must be true; timeout_s must be positive')
        if not self.parent or not self.child or self.parent == self.child:
            raise ValueError('Parent and base frames must be different nonempty names')
        self.reference = None
        self.reset_requested = False
        self.last_received_ns = 0
        self.last_clock_ns = None
        self.last_usable = None
        self.warned_stale = False
        self.pending = deque(maxlen=128)
        self.waiting_reason = 'No IMU messages received; check the bridge and ROS_DOMAIN_ID'
        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Rg2FtImuState, 'rg2ft/imu_state', self.receive, qos_profile_sensor_data)
        self.reset = self.create_service(Trigger, '~/reset_reference', self.reset_reference)
        # /clock and the IMU travel on different topics. Retry an acquisition
        # after its clock arrives, even if the simulation has since paused.
        self.timer = self.create_timer(0.02, self.check_age,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('IMU view: roll and pitch follow gravity, with world +Z up. '
                               'Heading and translation stay fixed; this view does not control the gripper.')

    def reset_reference(self, _request, response):
        # Re-zero only after this explicit request, and only with a new sample.
        # Keep the duplicate checks so a cached status cannot become a new pose.
        self.reset_requested = True
        self.pending.clear()
        response.success = True
        response.message = 'The next fresh IMU reading will define the upright display pose'
        return response

    def check_age(self):
        self.flush_pending(self.clock_now())
        if (self.last_usable is None or time.monotonic()-self.last_usable >= self.timeout) and not self.warned_stale:
            self.get_logger().warning('No fresh IMU data for the pose view: ' + self.waiting_reason)
            self.warned_stale = True

    def clock_now(self):
        now_ns = self.get_clock().now().nanoseconds
        if self.last_clock_ns is not None and now_ns < self.last_clock_ns:
            # A simulation or bag restart returns to the gravity-based view.
            # Do not wait for its clock to catch up to the previous run.
            self.reference = None
            self.reset_requested = False
            self.last_received_ns = 0
            self.pending.clear()
        self.last_clock_ns = now_ns
        return now_ns

    def receive(self, message):
        now_ns = self.clock_now()
        stamp = message.received_time
        stamp_ns = stamp.sec*1_000_000_000 + stamp.nanosec
        # Require a fresh SDK observation and ROS receipt. Never refresh an old
        # pose with a new timestamp when the sensor stops or feedback is lost.
        ros_age = (now_ns-stamp_ns)/1e9
        if (not message.usable or not message.available
                or not math.isfinite(message.response_age_s)
                or not 0 <= message.response_age_s < self.timeout):
            self.pending.clear()
            self.waiting_reason = 'The IMU reports unavailable or stale data; check the bridge log'
            return
        if stamp_ns <= self.last_received_ns:
            return
        if not -self.timeout < ros_age < self.timeout:
            self.waiting_reason = 'IMU and viewer timestamps differ; check backend and /clock'
            return
        if ros_age < 0 and not self.get_parameter('use_sim_time').value:
            return
        if self.pending:
            previous = self.pending[-1][1]
            previous_ns = previous.received_time.sec*10**9 + previous.received_time.nanosec
            if stamp_ns <= previous_ns:
                return  # Duplicates cannot renew the pending sample's age.
        self.pending.append((time.monotonic(), deepcopy(message)))
        self.flush_pending(now_ns)

    def flush_pending(self, now_ns):
        while self.pending:
            received, message = self.pending[0]
            stamp_ns = message.received_time.sec*10**9 + message.received_time.nanosec
            age = time.monotonic()-received+message.response_age_s
            if age >= self.timeout or (now_ns-stamp_ns)/1e9 >= self.timeout:
                self.pending.popleft()
                self.waiting_reason = 'The last IMU sample is stale'
                continue
            if stamp_ns > now_ns:
                self.waiting_reason = 'Waiting for /clock to reach the IMU acquisition time'
                return
            self.pending.popleft()
            self.publish_pose(message, stamp_ns)

    def publish_pose(self, message, stamp_ns):
        try:
            q = normalized(message.tilt_wxyz)
            if self.reset_requested:
                self.reference = q
                self.reset_requested = False
            orientation = (gravity_orientation(q) if self.reference is None
                           else relative_orientation(q, self.reference))
        except ValueError:
            return
        transform = TransformStamped()
        transform.header.stamp = message.received_time
        transform.header.frame_id = self.parent
        transform.child_frame_id = self.child
        transform.transform.rotation.w, transform.transform.rotation.x, \
            transform.transform.rotation.y, transform.transform.rotation.z = orientation
        self.broadcaster.sendTransform(transform)
        self.last_received_ns = stamp_ns
        self.last_usable = time.monotonic()
        self.warned_stale = False
        self.waiting_reason = 'Waiting for an IMU reading'


def main():
    rclpy.init()
    node = ImuGripperPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
