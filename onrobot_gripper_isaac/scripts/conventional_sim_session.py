"""Acknowledged conventional sessions for standard 2FG and rubber RG grippers.

The physics callback calls step(). ROS callbacks only queue messages. Commands
use full aperture metres and newtons. Speed is metres per second for 2FG and must
be zero for RG, whose force selects its unloaded trajectory.
Feedback is measured physical jaw motion and simulated one-jaw contact force.
"""
from collections import deque
from dataclasses import dataclass, replace
import math
import threading
import time
import uuid

VERSION = 1
MAX_SEQUENCE = 2**53 - 1
BIND, MOVE, STOP, RECOVER, HEARTBEAT, REALTIME_POSITION, REALTIME_VELOCITY = range(7)
MOTION_OPERATIONS = (MOVE, REALTIME_POSITION, REALTIME_VELOCITY)
from rg2ft_sim_coordinates import Rg2FtCoordinates, MAXIMUM_ANGULAR_VELOCITY, SIMULATION_JOINT_TOLERANCE
IDLE, MOVING, STOPPING, REACHED, GRASPED, FAULT = range(6)


@dataclass(frozen=True)
class ModelLimits:
    lower: float
    upper: float
    stroke: float
    minimum_force: float
    maximum_force: float
    minimum_joint: float = 0.
    configuration: str = "standard_outward"
    native_assembly: str = ''


MODEL_LIMITS = {
    '2fg7': ModelLimits(.033, .071, .019, 20., 140.),
    '2fg14': ModelLimits(.055, .105, .025, 40., 280.),
    'rg2ft': ModelLimits(0., .100, 1.1881, .05, 40., 0., 'standard_rg2ft'),
}
# Native USD limits are float degrees. RG conversion itself belongs to the
# accepted native Config; these endpoints identify the supported standard assets.
for _model, _degrees, _length, _lateral, _offset, _force in (
        ('rg2', 70.05999755859375, .055, .0025, -.0039, 40.),
        ('rg6', 68.3424072265625, .080, .0042, -.0016, 120.)):
    _upper = math.radians(_degrees)
    _phase = math.asin(_lateral / _length)
    MODEL_LIMITS[_model] = ModelLimits(0., 2*_length*math.sin(_upper-_phase)+_offset,
        _upper, 0., _force, _phase+math.asin(-_offset/(2*_length)), 'standard_rg')


INWARD_ASSEMBLY = 'inward_standard_silicone'
CONFIGURED_LIMITS = {
    ('2fg7', 'standard_inward'): replace(MODEL_LIMITS['2fg7'], lower=0., upper=.037, minimum_joint=.0005,
                                         configuration='standard_inward', native_assembly=INWARD_ASSEMBLY),
    ('2fg14', 'standard_inward'): replace(MODEL_LIMITS['2fg14'], lower=.00498, upper=.05498,
                                          configuration='standard_inward', native_assembly=INWARD_ASSEMBLY),
    ('2fg7', 'aluminum_outward'): replace(MODEL_LIMITS['2fg7'], lower=.035, upper=.073,
                                          configuration='aluminum_outward', native_assembly='outward_standard_aluminum'),
    ('2fg7', 'aluminum_inward'): replace(MODEL_LIMITS['2fg7'], lower=.001, upper=.039,
                                         configuration='aluminum_inward', native_assembly='inward_standard_aluminum'),
}


# The X assemblies store their full-open stops as float degrees and publish
# decimal aperture limits. Measured gaps retain the native sine-law precision.
for _model, _degrees, _gap, _offset, _length, _lateral in (
        ('rg2', 75.26380920410156, .1008, -.0042, .055, .0025),
        ('rg6', 74.36125946044922, .1508, -.0008, .080, .0042)):
    CONFIGURED_LIMITS[_model, 'x_rg'] = replace(
        MODEL_LIMITS[_model], upper=_gap, stroke=math.radians(_degrees),
        minimum_joint=math.asin(_lateral / _length) + math.asin(-_offset / (2 * _length)),
        configuration='x_rg', native_assembly='x_shape')


def model_limits(model, configuration=None):
    limits = CONFIGURED_LIMITS.get((model, configuration), MODEL_LIMITS.get(model))
    if limits is None or configuration not in (None, limits.configuration):
        raise ValueError('Unsupported conventional Isaac model or configuration')
    return limits


def selected_configuration(model, mounting, fingertip):
    if model in ('rg2', 'rg6'):
        if mounting in (None, 'inward'):
            if fingertip in (None, 'standard_rubber'):
                return 'standard_rg'
            if fingertip == 'x_rubber':
                return 'x_rg'
    elif model in ('2fg7', '2fg14') and mounting in (None, 'outward', 'inward'):
        if fingertip in (None, 'standard_silicone'):
            return 'standard_' + (mounting or 'outward')
        if model == '2fg7' and fingertip == 'standard_aluminum':
            return 'aluminum_' + (mounting or 'outward')
    raise ValueError(f'Unsupported conventional selection for {model}: mounting={mounting}, fingertip={fingertip}')


def validate_native_config(model, config, configuration=None):
    limits = model_limits(model, configuration)
    tolerance = 1e-7 if model.startswith('rg') else 0.
    if model == 'rg2ft':
        checks = ((getattr(config, 'joint_upper_rad', math.nan), limits.stroke),
                  (getattr(config, 'minimum_native_width_m', math.nan), limits.lower),
                  (getattr(config, 'maximum_native_width_m', math.nan), limits.upper))
    elif model.startswith('rg'):
        if getattr(config, 'fingertip', 'standard_rubber') != (limits.native_assembly or 'standard_rubber'):
            raise ValueError('Native RG fingertip must match the conventional session')
        if limits.configuration == 'x_rg':
            tolerance = 0.
        checks = ((getattr(config, 'closed_angle_rad', math.nan), limits.minimum_joint),
                  (getattr(config, 'joint_upper_rad', math.nan), limits.stroke),
                  (getattr(config, 'maximum_aperture_m', math.nan), limits.upper))
        if limits.configuration == 'x_rg':
            checks += ((getattr(config, 'joint_lower_rad', math.nan), limits.minimum_joint),
                       (getattr(config, 'gap_offset_m', math.nan), -.0008 if model == 'rg6' else -.0042),
                       (getattr(config, 'length_m', math.nan), .080 if model == 'rg6' else .055))
    else:
        # Standard-only helpers predate stroke_min_m and start at zero.
        missing_min = math.nan if limits.native_assembly else 0.
        checks = ((getattr(config, 'stroke_min_m', missing_min), limits.minimum_joint),
                  (getattr(config, 'closed_aperture_m', math.nan), limits.lower),
                  (getattr(config, 'stroke_max_m', math.nan), limits.stroke))
    if getattr(config, 'model', None) != model or any(
            not math.isfinite(a) or abs(a-b) > tolerance for a, b in checks):
        raise ValueError('Native controller model and geometry must match the conventional session')


def counter(value, *, zero=False):
    return (isinstance(value, int) and not isinstance(value, bool)
            and (0 if zero else 1) <= value <= MAX_SEQUENCE)


@dataclass(frozen=True)
class Request:
    protocol_version: int
    operation: int
    model: str
    configuration: str
    simulation_id: str
    client_id: str
    sequence: int
    heartbeat: int
    state_sequence: int
    request_sequence: int
    position: float
    force_n: float = 20.
    speed_m_s: float = .08
    mechanism_angular_velocity: float = 0.

    @classmethod
    def from_message(cls, message):
        values = {name: getattr(message, name) for name in cls.__dataclass_fields__
                  if name != 'mechanism_angular_velocity'}
        values['mechanism_angular_velocity'] = getattr(message, 'mechanism_angular_velocity', 0.)
        return cls(**values)


class ConventionalSimSession:
    """Own one bridge client and reject old or unacknowledged motion.

    The adapter provides command(aperture, force[, speed]), stop(), reset(), ready, last_error and
    all_fingers_stopped, based on fresh measurements of every finger.
    A state sample supplied to step() must come from the live articulation.
    Receipt time and lease checks use a monotonic wall clock; trajectory timing
    remains the adapter's physics time.
    """

    def __init__(self, adapter, *, model="2fg7", configuration=None, timeout=.25,
                 clock=time.monotonic, simulation_id=None):
        limits = model_limits(model, configuration)
        configuration = limits.configuration
        if getattr(adapter, 'model', None) != model:
            raise ValueError('Native controller model and geometry must match the conventional session')
        if model in ('2fg7', '2fg14'):
            assembly = limits.native_assembly or 'outward_standard_silicone'
            if getattr(adapter, 'assembly', 'outward_standard_silicone') != assembly:
                raise ValueError('Native controller assembly must match the conventional session')
        validate_native_config(model, getattr(adapter, 'config', None), configuration)
        self.rg = model.startswith('rg')
        self.rg2ft = model == 'rg2ft'
        self.version = 2 if self.rg2ft else VERSION
        self.active_mode = 0
        self._last_realtime = None
        self._last_motion = None
        self.limits = limits
        lower, upper = limits.lower, limits.upper
        if not all(math.isfinite(v) for v in (lower, upper, timeout)) or not (
                lower < upper and 0 < timeout <= 2):
            raise ValueError('Invalid joint bounds or feedback timeout')
        self.adapter, self.model, self.configuration = adapter, model, configuration
        self.lower, self.upper, self.timeout, self.clock = lower, upper, timeout, clock
        self.simulation_id = simulation_id or uuid.uuid4().hex
        self.client_id = ''
        self.sample = self.command = self.heartbeat = 0
        self.applied = self.rejected = self.stop_ack = 0
        self.recovery_request = self.recovery_result = self.recovery_reason = 0
        self.faulted = False
        self._command_timeout_time = None
        self.reason = ''
        self.watchdog_stops = 0
        self.last_watchdog_reason = ''
        self._last_valid_sample = None
        self._lease = None
        self._last_time = None
        self._last_fingerprint = None
        self._discarded_through = 0
        self._emitted = deque(maxlen=1024)
        self._pending = deque()
        self._lock = threading.Lock()
        self._overflow = False
        self._stop_request = self._recover_request = 0
        self._issued_sample = 0
        self._stationary = 0.
        self._stop_needed = False
        self._interrupting = False
        self._position = self._velocity = math.nan
        self.force_n = math.nan
        self.in_contact = False
        self.finger_positions = self.finger_velocities = [math.nan, math.nan]
        self._valid = False
        self._motion = 'uninitialized'

    def receive(self, message):
        """Queue an immutable packet without touching simulation physics."""
        try:
            request = Request.from_message(message)
        except (TypeError, AttributeError):
            with self._lock:
                self._overflow = True
            return
        with self._lock:
            if len(self._pending) >= 32:
                self._overflow = True
                return
            self._pending.append(request)

    def interrupt(self, reason):
        """Cancel on a physics pause/reset or bridge failure. Keep recovery explicit."""
        if self._interrupting:
            return
        self._interrupting = True
        self._command_timeout_time = None
        invalidate = bool(self.client_id) or not self.faulted
        self.faulted = True
        self.active_mode = 0
        self._last_realtime = None
        self._last_motion = None
        self.reason = str(reason)
        self._recover_request = 0
        self._stop_needed = True
        self._stationary = 0.
        if invalidate:
            # A new epoch fences packets already queued in DDS, including a
            # pending reset. Rebind while stopped, then explicitly recover.
            self.simulation_id = uuid.uuid4().hex
            self.client_id = ''
            self.command = self.heartbeat = self._discarded_through = 0
            self.applied = self.rejected = self.stop_ack = 0
            self.recovery_request = self.recovery_result = self.recovery_reason = 0
            self._stop_request = 0
            self._lease = self._last_fingerprint = None
            self._emitted.clear()
            with self._lock:
                self._pending.clear()
        try:
            self.adapter.stop()
            self._stop_needed = False
        except Exception as error:
            self.reason += '; Stop failed: ' + str(error)
        finally:
            self._interrupting = False

    def _valid_packet(self, r, now):
        if (r.protocol_version != self.version or r.model != self.model
                or r.configuration != self.configuration
                or r.simulation_id != self.simulation_id
                or not r.client_id or len(r.client_id) > 128
                or r.operation not in ((BIND, MOVE, STOP, RECOVER, HEARTBEAT, REALTIME_POSITION, REALTIME_VELOCITY)
                                       if self.rg2ft else (BIND, MOVE, STOP, RECOVER, HEARTBEAT))
                or not counter(r.sequence) or not counter(r.heartbeat)
                or not counter(r.state_sequence)
                or not counter(r.request_sequence, zero=r.operation in (BIND, HEARTBEAT))
                or not all(isinstance(v, (float, int)) and math.isfinite(v)
                           for v in (r.position, r.force_n, r.speed_m_s, r.mechanism_angular_velocity))):
            return False
        return any(sample == r.state_sequence and 0 <= now-sent <= self.timeout
                   for sample, sent in self._emitted)

    def _apply(self, r, now):
        if not self._valid_packet(r, now):
            if r.client_id == self.client_id and self.client_id and r.simulation_id == self.simulation_id:
                self.interrupt('Malformed or expired command from the bound ROS client')
            return
        if r.operation == BIND:
            if r.client_id != self.client_id:
                if self.client_id and self._lease is not None and now-self._lease <= self.timeout:
                    return
                if self.client_id:
                    self.interrupt('The previous ROS client disconnected; request recovery')
                    return
                self.client_id = r.client_id
                self.command = self.heartbeat = 0
                self.applied = self.rejected = self.stop_ack = 0
                self.recovery_request = self.recovery_result = self.recovery_reason = 0
                self._stop_request = self._recover_request = 0
                self._last_fingerprint = None
                self._discarded_through = 0
        elif r.client_id != self.client_id:
            return
        if r.heartbeat <= self.heartbeat:
            return
        fingerprint = (r.operation, r.request_sequence, r.position, r.force_n, r.speed_m_s, r.mechanism_angular_velocity)
        if r.operation == HEARTBEAT:
            if r.sequence != self.command:
                return
            self.heartbeat, self._lease = r.heartbeat, now
            return
        if r.sequence < self.command:
            return
        if self.command < r.sequence <= self._discarded_through:
            return
        if r.sequence == self.command:
            if fingerprint != self._last_fingerprint:
                self.interrupt('A repeated command changed its contents')
                return
            # A retry may renew the connection, but never restart the operation.
            self.heartbeat, self._lease = r.heartbeat, now
            return
        self.command, self.heartbeat, self._lease = r.sequence, r.heartbeat, now
        self._last_fingerprint = fingerprint
        if r.operation == BIND:
            return
        if r.operation == STOP:
            self.active_mode = 0
            self._last_realtime = None
            self._last_motion = None
            self._stop_request = r.request_sequence
            self._recover_request = 0
            self._issued_sample = self.sample
            self._stationary = 0.
            try:
                self.adapter.stop()
            except Exception as error:
                self.interrupt(str(error))
            return
        if r.operation == RECOVER:
            self.recovery_request = r.request_sequence
            self.recovery_result = self.recovery_reason = 0
            if (not self._valid or self._stationary < .1 or
                    self._motion in ('moving', 'settling', 'stopping')):
                self.recovery_result, self.recovery_reason = 2, 8
                return
            self._recover_request = r.request_sequence
            self._issued_sample = self.sample
            return
        # Move results belong to this wire operation. Controller-local request
        # tokens may restart after reclaim, while wire sequences keep advancing.
        self.applied = self.rejected = 0
        realtime = r.operation in (REALTIME_POSITION, REALTIME_VELOCITY)
        velocity = r.operation == REALTIME_VELOCITY
        if (self.faulted or not self._valid or not self.adapter.ready
                or self._stop_request or self._recover_request
                or (self._motion in ('moving', 'settling', 'stopping') and not realtime)
                or (self.active_mode == 1 and realtime)
                or (self.active_mode in (2, 3) and not realtime)
                or (velocity and abs(r.mechanism_angular_velocity) > MAXIMUM_ANGULAR_VELOCITY)
                or (velocity and r.force_n != 0 and not 3. <= r.force_n <= 40.)
                or not self.lower <= r.position <= self.upper
                or (not velocity and (not 0 < r.force_n <= self.limits.maximum_force
                                     or r.force_n < self.limits.minimum_force))
                or (r.speed_m_s != 0 if self.rg else not 0 < r.speed_m_s <= .35)):
            self.rejected = r.request_sequence
            if not self.faulted:
                self.reason = 'Motion command rejected: check the control mode, current state and command limits'
            return
        try:
            if velocity:
                self.adapter.command_velocity(r.mechanism_angular_velocity, r.force_n)
            elif r.operation == REALTIME_POSITION:
                self.adapter.realtime_position(r.position, r.force_n)
            elif self.rg:
                self.adapter.command(r.position, r.force_n)
            else:
                self.adapter.command(r.position, r.force_n, r.speed_m_s)
            self.active_mode = 3 if velocity else (2 if realtime else 1)
            self._last_realtime = now if realtime else None
            self.applied = r.request_sequence
            self.reason = ''
            motion_key = (r.operation, r.position, r.force_n, r.mechanism_angular_velocity)
            if not realtime or motion_key != self._last_motion:
                self._stationary = 0.
                self._motion = 'moving'
            self._last_motion = motion_key
        except Exception as error:
            self.rejected = r.request_sequence
            self.reason = 'Native controller rejected the motion command: ' + str(error)
            if self.adapter.last_error:
                self.interrupt(str(error))

    def step(self, sample):
        try:
            position = (self.adapter.config.aperture(sample['position']) if self.rg
                        else self.lower + 2*(sample['position'] - self.limits.minimum_joint))
            velocity = (self.adapter.config.jacobian(sample['position']) * sample['velocity']
                        if self.rg else 2*sample['velocity'])
        except ValueError:
            position = velocity = math.nan
        sim_time, dt = sample['time_s'], sample['dt_s']
        motion = {'idle': 'idle', 'position_done': 'reached',
                  'brake_hold': 'grasped', 'contact_hold': 'grasped', 'fault': 'fault'}.get(sample['mode'], 'moving' if sample['mode'] in
                    ('delay', 'cruise', 'slowdown', 'position', 'contact_probe', 'apply_force', 'moving', 'apply_contact') else 'unknown')
        self.force_n, self.in_contact = sample['force_n'], sample['in_contact']
        self.finger_positions = list(sample['finger_positions'])
        self.finger_velocities = list(sample['finger_velocities'])
        """Apply queued requests once, then return one coherent measured state."""
        now = self.clock()
        joint_tolerance = SIMULATION_JOINT_TOLERANCE if self.rg2ft else 1e-6
        self._valid = (all(math.isfinite(v) for v in (position, velocity, sim_time, dt))
                       and (Rg2FtCoordinates.aperture(self.limits.stroke+joint_tolerance) <= position <=
                            Rg2FtCoordinates.aperture(-joint_tolerance) if self.rg2ft else
                            self.lower-1e-5 <= position <= self.upper+1e-5)
                       and 0 < dt <= .1 and sim_time >= 0
                       and (self._last_time is None or sim_time > self._last_time)
                       and motion in ('idle', 'moving', 'settling', 'stopping',
                                      'stopped', 'reached', 'grasped', 'fault')
                       and len(self.finger_positions) == len(self.finger_velocities) == 2
                       and all(math.isfinite(v) for v in (*self.finger_positions, *self.finger_velocities, self.force_n))
                       and all(self.limits.minimum_joint-joint_tolerance <= v <= self.limits.stroke+joint_tolerance for v in self.finger_positions)
                       and self.force_n >= 0)
        self._position, self._velocity, self._motion = position, velocity, motion
        self._last_time = sim_time
        if self.sample >= MAX_SEQUENCE:
            self.interrupt('Simulation sample counter exhausted; restart the bridge')
            self._valid = False
        else:
            self.sample += 1
        if self._valid:
            self._last_valid_sample = now
        if not self._valid:
            self.interrupt('Invalid or non-advancing simulation feedback')
        elif motion == 'fault':
            if not self.faulted:
                self.interrupt(self.adapter.last_error or 'The native motion controller faulted')
        elif self.adapter.last_error:
            if not self.faulted:
                self.interrupt(self.adapter.last_error)
        if self._stop_needed:
            try:
                self.adapter.stop()
                self._stop_needed = False
            except Exception:
                pass  # The adapter pauses on failed Stop; keep the fault latched.
        self._stationary = (self._stationary+dt if self._valid and abs(velocity) <= .002
                            and self.adapter.all_fingers_stopped
                            and motion not in ('moving', 'settling', 'stopping')
                            and not self._stop_needed else 0.)
        self.service()
        with self._lock:
            pending, self._pending = self._pending, deque()
            overflow, self._overflow = self._overflow, False
        if overflow:
            self.interrupt('Too many queued ROS commands')
            pending.clear()
        # Stop wins over any earlier Move in this physics step. Old requests
        # are still consumed in order so a retry cannot execute them later.
        pending = list(pending)
        epoch_before = self.simulation_id
        discarded = 0
        for i, r in enumerate(pending):
            # Resolve ownership after any BIND in this batch. A discarded
            # out-of-order Move remains consumed even when its ID is newer
            # than the Stop. It must not run when its identical packet retries.
            if (r.operation in MOTION_OPERATIONS and r.client_id == self.client_id and
                    r.sequence > self.command and self._valid_packet(r, now) and
                    any(stop.operation == STOP and stop.client_id == self.client_id
                        and stop.sequence > self.command and stop.heartbeat > self.heartbeat
                        and self._valid_packet(stop, now) for stop in pending[i+1:])):
                self.rejected = r.request_sequence
                discarded = max(discarded, r.sequence)
                continue
            self._apply(r, now)
        if self.simulation_id == epoch_before:
            self._discarded_through = max(self._discarded_through, discarded)
        if self._valid and self._stationary >= .1 and self.sample > self._issued_sample:
            if self._stop_request and not self._stop_needed:
                self.stop_ack, self._stop_request = self._stop_request, 0
            if (self._recover_request and not self._stop_needed and self.client_id
                    and self._lease is not None and now-self._lease <= self.timeout):
                try:
                    self.adapter.reset()
                    self.faulted, self.reason = False, ''
                    self.recovery_result, self.recovery_reason = 1, 0
                    self._motion = 'idle'
                except Exception as error:
                    self.recovery_result, self.recovery_reason = 2, 5
                    self.interrupt(str(error))
                self._recover_request = 0
        self._emitted.append((self.sample, now))
        return self.state(now)

    def _lease_expired(self, now):
        # Reserve at most 50 ms for application servicing before the advertised
        # maximum lease. If the application itself stalls, step checks this
        # before any resumed drive output.
        return now-self._lease >= self.timeout-min(.05, self.timeout*.2)

    def service(self):
        """Called by the application owner during Pause as well as Play."""
        now = self.clock()
        if self._last_realtime is not None and now-self._last_realtime >= self.timeout:
            live_client = bool(self.client_id and self._lease is not None and
                               not self._lease_expired(now) and not self.faulted)
            self._watchdog_stop('Realtime command stream timed out; request recovery')
            if live_client and not self._stop_needed:
                self._command_timeout_time = self._last_time
        if self.client_id and self._lease is not None and self._lease_expired(now):
            self._watchdog_stop('ROS command heartbeat timed out; request recovery')

    def _watchdog_stop(self, reason):
        # interrupt() clears both expired leases before attempting Stop. Failed
        # writes can be retried without counting another command timeout.
        self.watchdog_stops += 1
        self.last_watchdog_reason = reason
        self.interrupt(reason)

    def permits_sensor_sample(self, time_s):
        """A motion-only timeout does not invalidate later sensor acquisitions."""
        # A watchdog can trip in the post-physics callback. The native Stop
        # takes effect on the next pre-physics callback, not on the sample
        # already in hand. Compare acquisition times, including on republish.
        return not self.faulted or (
            self._command_timeout_time is not None and time_s > self._command_timeout_time
            and self._valid and self._motion != 'fault' and self.adapter.ready and not self.adapter.last_error)

    def watchdog_diagnostics(self):
        """Return bridge-only timeout history without changing the state message."""
        return dict(bridge_watchdog_stops=self.watchdog_stops,
                    last_watchdog_reason=self.last_watchdog_reason,
                    watchdog_active=False, faulted=self.faulted, reason=self.reason,
                    bridge_update_age_s=None if self._last_valid_sample is None else
                    max(0., self.clock()-self._last_valid_sample))

    def state(self, now=None):
        now = self.clock() if now is None else now
        motion = {'moving': MOVING, 'settling': MOVING, 'stopping': STOPPING,
                  'reached': REACHED, 'grasped': GRASPED, 'fault': FAULT}.get(self._motion, IDLE)
        if self._stop_request:
            motion = STOPPING
        return dict(protocol_version=self.version, model=self.model, active_mode=self.active_mode,
                    configuration=self.configuration, simulation_id=self.simulation_id,
                    client_id=self.client_id, sample_sequence=self.sample,
                    valid=self._valid, ready=bool(self._valid and self.client_id and
                        not self.faulted and self.adapter.ready and self._motion not in ('fault', 'uninitialized')), faulted=self.faulted,
                    recovery_ready=bool(self._valid and self._stationary >= .1
                                        and not self._stop_needed),
                    position=self._position, velocity=self._velocity,
                    finger_positions=self.finger_positions, finger_velocities=self.finger_velocities,
                    force_n=self.force_n, in_contact=self.in_contact,
                    minimum_position=self.lower, maximum_position=self.upper,
                    motion=motion, command_sequence=self.command,
                    applied_request=self.applied, rejected_request=self.rejected,
                    stop_ack=self.stop_ack, recovery_request=self.recovery_request,
                    recovery_result=self.recovery_result, recovery_reason=self.recovery_reason,
                    reason=self.reason[:512])
