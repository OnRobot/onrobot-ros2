"""Acknowledged Move/Stop sessions for the 3FG Isaac bridge.

The physics callback calls step(). ROS callbacks only queue messages. Positions
are physical joint radians; no force value is sent to the articulation.
"""
from collections import deque
from dataclasses import dataclass
import math
import threading
import time
import uuid

VERSION = 1
MAX_SEQUENCE = 2**53 - 1
BIND, MOVE, STOP, RECOVER, HEARTBEAT = range(5)
IDLE, MOVING, STOPPING, REACHED, OBSTRUCTED, FAULT = range(6)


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

    @classmethod
    def from_message(cls, message):
        return cls(**{name: getattr(message, name) for name in cls.__dataclass_fields__})


class ThreeFingerSimSession:
    """Own one bridge client and reject old or unacknowledged motion.

    The adapter provides move(radians), stop(), reset(), ready, last_error and
    all_fingers_stopped, based on fresh measurements of every finger.
    A state sample supplied to step() must come from the live articulation.
    Receipt time and lease checks use a monotonic wall clock; trajectory timing
    remains the adapter's physics time.
    """

    def __init__(self, adapter, model, configuration, lower, upper, *, timeout=.25,
                 clock=time.monotonic, simulation_id=None):
        if model not in ('3fg15', '3fg25') or not configuration:
            raise ValueError('A 3FG model and stock assembly are required')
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
        self.reason = ''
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
        self._valid = False
        self._motion = 'uninitialized'

    def receive(self, message):
        """Queue an immutable packet without touching simulation physics."""
        try:
            request = Request.from_message(message)
        except (TypeError, AttributeError):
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
        invalidate = bool(self.client_id) or not self.faulted
        self.faulted = True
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
        if (r.protocol_version != VERSION or r.model != self.model
                or r.configuration != self.configuration
                or r.simulation_id != self.simulation_id
                or not r.client_id or len(r.client_id) > 128
                or r.operation not in (BIND, MOVE, STOP, RECOVER, HEARTBEAT)
                or not counter(r.sequence) or not counter(r.heartbeat)
                or not counter(r.state_sequence)
                or not counter(r.request_sequence, zero=r.operation in (BIND, HEARTBEAT))
                or not math.isfinite(r.position)):
            return False
        return any(sample == r.state_sequence and 0 <= now-sent <= self.timeout
                   for sample, sent in self._emitted)

    def _apply(self, r, now):
        if not self._valid_packet(r, now):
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
        fingerprint = (r.operation, r.request_sequence, r.position)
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
        if (self.faulted or not self._valid or not self.adapter.ready
                or self._stop_request or self._recover_request
                or self._motion in ('moving', 'settling', 'stopping')
                or not self.lower <= r.position <= self.upper):
            self.rejected = r.request_sequence
            return
        try:
            self.adapter.move(r.position)
            self.applied = r.request_sequence
            self._stationary = 0.
            self._motion = 'moving'
        except Exception as error:
            self.rejected = r.request_sequence
            if self.adapter.last_error:
                self.interrupt(str(error))

    def step(self, position, velocity, sim_time, dt, motion):
        """Apply queued requests once, then return one coherent measured state."""
        now = self.clock()
        self._valid = (all(math.isfinite(v) for v in (position, velocity, sim_time, dt))
                       and self.lower-1e-5 <= position <= self.upper+1e-5
                       and 0 < dt <= .1 and sim_time >= 0
                       and (self._last_time is None or sim_time > self._last_time)
                       and motion in ('idle', 'moving', 'settling', 'stopping',
                                      'stopped', 'reached', 'obstructed', 'fault'))
        self._position, self._velocity, self._motion = position, velocity, motion
        self._last_time = sim_time
        if self.sample >= MAX_SEQUENCE:
            self.interrupt('Simulation sample counter exhausted; restart the bridge')
            self._valid = False
        else:
            self.sample += 1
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
        self._stationary = (self._stationary+dt if self._valid and abs(velocity) <= .02
                            and self.adapter.all_fingers_stopped
                            and motion not in ('moving', 'settling', 'stopping')
                            and not self._stop_needed else 0.)
        if self.client_id and self._lease is not None and now-self._lease > self.timeout:
            self.interrupt('ROS command heartbeat timed out; request recovery')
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
            if (r.operation == MOVE and r.client_id == self.client_id and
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

    def state(self, now=None):
        now = self.clock() if now is None else now
        motion = {'moving': MOVING, 'settling': MOVING, 'stopping': STOPPING,
                  'reached': REACHED, 'obstructed': OBSTRUCTED, 'fault': FAULT}.get(self._motion, IDLE)
        if self._stop_request:
            motion = STOPPING
        return dict(protocol_version=VERSION, model=self.model,
                    configuration=self.configuration, simulation_id=self.simulation_id,
                    client_id=self.client_id, sample_sequence=self.sample,
                    valid=self._valid, ready=bool(self._valid and self.client_id and
                        not self.faulted and self.adapter.ready and self._motion not in ('fault', 'uninitialized')), faulted=self.faulted,
                    recovery_ready=bool(self._valid and self._stationary >= .1
                                        and not self._stop_needed),
                    position=self._position, velocity=self._velocity,
                    minimum_position=self.lower, maximum_position=self.upper,
                    motion=motion, command_sequence=self.command,
                    applied_request=self.applied, rejected_request=self.rejected,
                    stop_ack=self.stop_ack, recovery_request=self.recovery_request,
                    recovery_result=self.recovery_result, recovery_reason=self.recovery_reason,
                    reason=self.reason)
