"""Publish ideal physics IMU readings in ROS sensor axes and the RG2-FT tilt API."""
import math
import time


def convert_imu_sample(sample):
    """Validate one acquisition without changing its time, counter or axes."""
    if not isinstance(sample, dict):
        raise ValueError('IMU sample must be a mapping')
    frame = sample.get('frame')
    if not isinstance(frame, str) or not frame.endswith('/Geometry/body_link/frames/imu_link'):
        raise ValueError('IMU sample has the wrong sensor frame')
    sequence = sample.get('sequence')
    if type(sequence) is not int or not 1 <= sequence <= 2**53-1:
        raise ValueError('IMU sequence must be a positive integer')
    result = dict(sequence=sequence)
    for key, size in (('orientation_xyzw', 4), ('angular_velocity_rad_s', 3), ('acceleration_m_s2', 3)):
        value = sample.get(key)
        if not isinstance(value, (tuple, list)) or len(value) != size or not all(
                type(v) in (int, float) and math.isfinite(v) for v in value):
            raise ValueError('Invalid IMU ' + key)
        result[key] = list(map(float, value))
    q = result['orientation_xyzw']
    norm = math.sqrt(sum(v*v for v in q))
    if abs(norm-1.) > .001:
        raise ValueError('IMU orientation must be normalized')
    # The public sensor reports tilt only, including with older controller tools
    # that supplied the complete simulated orientation.
    x, y, z, w = (v/norm for v in q)
    tilt = _tilt_from_up((2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)))
    result['orientation_xyzw'] = [*tilt[1:], tilt[0]]
    for key in ('time_s', 'window_s'):
        value = sample.get(key)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError('Invalid IMU ' + key)
        result[key] = float(value)
    if not 0 < result['window_s'] <= min(.1, result['time_s'] + 1e-9):
        raise ValueError('Invalid IMU acquisition window')
    return result


def tilt_wxyz(sensor_xyzw):
    """Express roll/pitch in the device's tilt axes, with no heading estimate."""
    x, y, z, w = sensor_xyzw
    # World up in the tilt axes, which reverse the sensor's X/Y directions.
    return _tilt_from_up((-2*(x*z-w*y), -2*(y*z+w*x), 1-2*(x*x+y*y)))


def _tilt_from_up(up):
    horizontal = math.hypot(up[1], up[2])
    roll = math.atan2(up[1], up[2]) if horizontal > 1e-10 else 0.
    pitch = math.atan2(-up[0], horizontal)
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    return [cr*cp, sr*cp, cr*sp, -sr*sp]


class Rg2FtSimImu:
    def __init__(self, node, adapter, session, *, prefix=''):
        from onrobot_gripper_msgs.msg import Rg2FtImuState
        from sensor_msgs.msg import Imu
        from rclpy.qos import qos_profile_sensor_data
        self.node, self.adapter, self.session = node, adapter, session
        self.Imu, self.State = Imu, Rg2FtImuState
        self.publisher = node.create_publisher(Imu, 'rg2ft/imu', qos_profile_sensor_data)
        self.status = node.create_publisher(Rg2FtImuState, 'rg2ft/imu_state', qos_profile_sensor_data)
        self.frame = prefix + 'imu_link'
        self.latest = None
        self.capture = None
        self.valid = False
        self.received = self.last_publish = 0.
        adapter.on_imu = self.observe

    def observe(self, sample):
        try:
            data = convert_imu_sample(sample)
        except (ValueError, TypeError, OverflowError):
            self.valid = False
            self.publish()
            return
        if self.capture != self.session.simulation_id:
            # A new command session is not a new IMU acquisition.
            if self.latest and (data['sequence'], data['time_s']) == (
                    self.latest['sequence'], self.latest['time_s']):
                if self.valid:
                    self.valid = False
                    self.publish()
                return
            self.latest = None
            self.capture = self.session.simulation_id
        if self.latest and (data['sequence'] <= self.latest['sequence'] or
                            data['time_s'] <= self.latest['time_s']):
            # A cached sample may be present between IMU ticks. It must not
            # refresh the wall-clock age or publish another standard Imu.
            if data != self.latest:
                self.valid = False
            return
        self.latest, self.valid, self.received = data, True, time.monotonic()
        self.publish(new_sample=True)

    def service(self):
        if time.monotonic()-self.last_publish >= .05:
            self.publish()

    def publish(self, *, new_sample=False):
        now = time.monotonic()
        state = self.State()
        state.header.stamp = self.node.get_clock().now().to_msg()
        state.yaw_observed = False
        state.available = bool(self.valid and self.latest is not None and
                               not self.adapter.native.snapshot().get('imu_error'))
        state.response_age_s = (
            max(0., now-self.received) if self.latest else math.nan)
        state.usable = bool(state.available and self.adapter.ready and
            self.adapter.native.timeline.is_playing() and
            self.session.permits_sensor_sample(self.latest['time_s']) and
            self.capture == self.session.simulation_id and state.response_age_s < .1)
        if self.latest is None:
            state.tilt_wxyz = [math.nan]*4
            state.acceleration_m_s2 = [math.nan]*3
        else:
            data = self.latest
            state.received_time.sec, state.received_time.nanosec = divmod(round(data['time_s']*1e9), 10**9)
            state.tilt_wxyz = tilt_wxyz(data['orientation_xyzw'])
            state.acceleration_m_s2 = data['acceleration_m_s2']
            if new_sample and state.usable:
                message = self.Imu()
                message.header.stamp = state.received_time
                message.header.frame_id = self.frame
                message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w = data['orientation_xyzw']
                message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = data['angular_velocity_rad_s']
                message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z = data['acceleration_m_s2']
                # Zero covariance means unknown, not a calibrated accuracy claim.
                self.publisher.publish(message)
        self.status.publish(state)
        self.last_publish = now
