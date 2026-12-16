"""Connect the canonical RG2-FT controller to the shared ROS simulation session."""
import math

from rg2ft_sim_coordinates import Rg2FtCoordinates


class Rg2FtIsaacAdapter:
    model = 'rg2ft'
    config = Rg2FtCoordinates()

    def __init__(self, controller):
        if (not all(hasattr(controller, name) for name in ('before_step', 'on_observation', 'on_imu'))
                or not all(callable(getattr(controller, name, None))
                           for name in ('joint_positions', 'command_velocity', 'stop'))):
            raise RuntimeError('RG2-FT controller tools do not support this ROS bridge. '
                               'Rebuild with the matching onrobot-isaacsim tools.')
        if any(getattr(controller, name) is not None for name in ('before_step', 'on_observation', 'on_imu')):
            raise RuntimeError('The RG2-FT controller already has an integration owner')
        kin = controller.kin
        self.driver = 'right_outer_proximal_finger_joint'
        self.follower = 'left_outer_proximal_finger_joint'
        if getattr(kin, 'driver', None) != self.driver:
            raise ValueError('RG2-FT requires the right outer joint drive (asset interface 2)')
        # USD stores float degrees; ROS uses rounded radians. Validate the
        # same geometry, then use the loaded controller's exact command limits.
        self._joint_bounds = (kin.lower, kin.upper)
        expected = (self.config.angle(.100), self.config.angle(0.))
        if any(not math.isfinite(actual) or abs(actual-target) > 1e-6
               for actual, target in zip(self._joint_bounds, expected)):
            raise ValueError('RG2-FT native joint limits do not match the ROS geometry')
        self.native = controller
        self.on_observation = None
        self.on_sensors = None
        self.on_imu = None
        self.before_step = None
        self.all_fingers_stopped = False
        self._previous = None
        self._last_command = None
        self._latest = None
        self.native.before_step = self._service
        self.native.on_observation = self._observe
        self.native.on_imu = self._observe_imu

    @property
    def ready(self):
        return self.native.ready and not self.native.faulted

    @property
    def last_error(self):
        return self.native.snapshot().get('error')

    @property
    def closed(self):
        return self.native.closed

    def _service(self):
        if self.before_step is not None:
            self.before_step()

    def _observe_imu(self, sample):
        # Independent acquisition: contact/command loops must not decimate IMU.
        if self.on_imu is not None:
            self.on_imu(sample)

    def command(self, native_width, force):
        self._last_command = None
        self.realtime_position(native_width, force)

    def realtime_position(self, native_width, force):
        q = self.config.angle(native_width)
        lower, upper = self._joint_bounds
        q = min(upper, max(lower, q))
        # Use exact normalized endpoints. Computing width at a joint stop can
        # round just outside 0-0.100 m and fail the native command validation.
        width = .100 if q == lower else 0. if q == upper else self.native.kin.width(q)
        command = ('position', native_width, force)
        # Repeated realtime position packets refresh the session watchdog, but
        # must not restart the approach or clear the contact controller integral.
        if command != self._last_command:
            self.native.command(width, force)
            self._last_command = command

    def command_velocity(self, mechanism_rate, force=0.):
        q = self.native.joint_positions()[self.driver]
        joint_rate = self.config.joint_velocity(mechanism_rate, q)
        command = ('velocity', joint_rate, force)
        if command != self._last_command:
            self.native.command_velocity(joint_rate, bounds=self._joint_bounds, force=force)
            self._last_command = command

    def stop(self):
        self._last_command = None
        self.native.stop()

    def reset(self):
        if not self.ready or self.last_error or not self.all_fingers_stopped:
            raise RuntimeError('Restore live stationary physics before recovery')
        self._last_command = None

    def _observe(self, state):
        sample = state['sample']
        time_s = sample['time_s']
        joints = self.native.joint_positions()
        if self._previous is None or time_s <= self._previous[0]:
            self._previous = (time_s, joints)
            self.all_fingers_stopped = False
            return
        dt = time_s-self._previous[0]
        previous = self._previous[1]
        if joints.keys() != previous.keys():
            raise ValueError('Articulation joints changed during simulation')
        velocities = {name: (value-previous[name])/dt for name, value in joints.items()}
        self._previous = (time_s, joints)
        # Read both physical fingers. Constraint correction can make solver qd
        # noisy, so velocity is displacement over this same acquisition window.
        q, v = joints[self.driver], velocities[self.driver]
        finger_q = [q, -joints[self.follower]]
        finger_v = [v, -velocities[self.follower]]
        if not all(math.isfinite(x) for x in (*joints.values(), *velocities.values(), dt)):
            raise ValueError('Incomplete simulated joint feedback')
        self.all_fingers_stopped = all(abs(v) < .02 for v in velocities.values())
        force = [sample['sensors'][side]['normal_force_n'] for side in ('left', 'right')]
        mode = {'idle': 'idle', 'stopped': 'idle', 'position': 'position_done',
                'force': 'contact_hold' if state['grip'] else 'apply_contact',
                'moving': 'moving'}.get(state.get('mode'), 'fault')
        observation = dict(position=q, velocity=v, finger_positions=finger_q,
            finger_velocities=finger_v, time_s=time_s, dt_s=dt, mode=mode,
            # Grip detection needs both pads. Tare needs both pads unloaded;
            # the native contact solver reports zero normal force off contact.
            force_n=sum(force)/2, in_contact=min(force) > .4, any_contact=any(v != 0. for v in force))
        self._latest = observation
        if self.on_observation is not None:
            self.on_observation(observation)
        if self.on_sensors is not None:
            self.on_sensors(sample, observation)

    def close(self):
        self.on_imu = None
        self.native.before_step = None
        self.native.on_observation = None
        self.native.on_imu = None
        try:
            self.native.disconnect()
        finally:
            if getattr(self.native, 'motion', None):
                self.native.motion.close()
        # This bridge owns its mounting-plane helper too. The standalone panel
        # may leave that helper attached for its mover UI; a closed bridge must
        # not leave callbacks or a queued base motion behind.
        return []
