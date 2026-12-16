"""Publish measured simulation contacts and ray distances through the RG2-FT UI API."""
import math
import time

from rg2ft_sim_sensors import convert_fingertip_sample
from rg2ft_sim_imu import Rg2FtSimImu


class Rg2FtSimTelemetry:
    def __init__(self, node, adapter, session, *, prefix='', enable_settings=False):
        from geometry_msgs.msg import WrenchStamped
        from onrobot_gripper_msgs.msg import Rg2FtState, Rg2FtSensorSettings
        from onrobot_gripper_msgs.srv import SetRg2FtProximityOffsets
        from std_srvs.srv import Trigger
        from rclpy.qos import qos_profile_sensor_data
        self.node, self.adapter, self.session = node, adapter, session
        self.imu = Rg2FtSimImu(node, adapter, session, prefix=prefix)
        self.prefix, self.enable_settings = prefix, enable_settings
        self.State, self.Settings, self.Wrench = Rg2FtState, Rg2FtSensorSettings, WrenchStamped
        self.publisher = node.create_publisher(Rg2FtState, 'rg2ft/state', qos_profile_sensor_data)
        self.settings_publisher = node.create_publisher(Rg2FtSensorSettings, 'rg2ft/sensor_settings', qos_profile_sensor_data)
        self.wrenches = {s: node.create_publisher(WrenchStamped, f'rg2ft/{s}_force_torque', qos_profile_sensor_data)
                        for s in ('left', 'right')}
        self.offsets = dict(left=0., right=0.)
        self.bias = {s: [0.]*6 for s in ('left', 'right')}
        self.latest = self.observation = None
        self.received = self.last_publish = 0.
        self.publication_sequence = 0
        self.capture_id = ''
        self.token_observation = 0
        self.accepted = {}
        self.last_change_at = None
        self.services = [
            node.create_service(SetRg2FtProximityOffsets, 'rg2ft/set_proximity_offsets', self.set_offsets),
            node.create_service(Trigger, 'rg2ft/zero_force_torque', lambda req, res: self.set_zero(res, True)),
            node.create_service(Trigger, 'rg2ft/unzero_force_torque', lambda req, res: self.set_zero(res, False)),
        ]
        adapter.on_sensors = self.observe

    def observe(self, sample, observation):
        converted = convert_fingertip_sample(sample, prefix=self.prefix)
        if self.latest is None or self.capture_id != self.session.simulation_id:
            self.latest = None
            self.capture_id = self.session.simulation_id
            self.accepted = {s: {'wrench': (0, None), 'proximity': (0, None)} for s in ('left', 'right')}
            self.last_change_at = None
        if self.latest and (converted['sequence'] <= self.latest['sequence'] or
                            converted['time_s'] <= self.latest['time_s']):
            raise ValueError('Simulated fingertip sample did not advance')
        # Match the public source-token vocabulary, including its 16-bit wrap.
        previous = self.latest
        self.token_observation = (0 if previous is None else
                                  3 if converted['sequence'] % 65536 < previous['sequence'] % 65536 else 2)
        self.latest, self.observation = converted, observation
        self.received = time.monotonic()
        if previous and converted['sequence'] % 65536 != previous['sequence'] % 65536:
            self.last_change_at = self.received
        for side in ('left', 'right'):
            for channel in ('wrench', 'proximity'):
                if converted[side][channel+'_valid']:
                    count, _ = self.accepted[side][channel]
                    self.accepted[side][channel] = (count + 1, self.received)
        self.publish(new_sample=True)

    def usable(self):
        return bool(self.latest and self.capture_id == self.session.simulation_id and self.adapter.ready and
                    self.session.permits_sensor_sample(self.latest['time_s']) and
                    self.adapter.native.timeline.is_playing() and
                    0 <= time.monotonic()-self.received < .1)

    def settings_reason(self, *, zero=False):
        if not self.enable_settings:
            return 'Start the Isaac bridge with --enable-sensor-settings to allow changes'
        if self.session.faulted or not self.usable() or not self.adapter.all_fingers_stopped:
            return 'Restore fresh stationary simulation feedback before changing settings'
        if self.session.active_mode or self.observation['mode'] not in ('idle', 'position_done'):
            return 'Press Stop and wait for idle before changing settings'
        if zero and (self.observation['any_contact'] or any(
                not self.latest[s]['wrench_valid'] for s in ('left', 'right'))):
            return 'F/T zero requires healthy sensors and no object contact'
        return ''

    def set_offsets(self, request, response):
        reason = self.settings_reason()
        values = (request.left_offset_m, request.right_offset_m)
        if not all(math.isfinite(v) and 0 <= v <= 3.2767 for v in values):
            reason = 'Offsets must be finite and within 0-3.2767 m'
        response.success = not reason
        if response.success:
            self.offsets = dict(zip(('left', 'right'), (round(v*10000)/10000 for v in values)))
        response.message = reason or 'Simulation offsets applied; they last until this bridge exits'
        self.publish()
        return response

    def set_zero(self, response, zero):
        reason = self.settings_reason(zero=zero)
        response.success = not reason
        if response.success:
            for side in ('left', 'right'):
                self.bias[side] = (self.latest[side]['force_n'] + self.latest[side]['torque_nm']) if zero else [0.]*6
        response.message = reason or 'Simulation F/T bias updated; contact control still uses unmodified contact forces'
        self.publish()
        return response

    def service(self):
        self.imu.service()
        # App updates continue during Pause. Publish invalidity at a bounded
        # wall-clock rate; never advance a frozen acquisition timestamp/token.
        if self.latest and time.monotonic()-self.last_publish >= .05:
            self.publish()

    def publish(self, *, new_sample=False):
        if self.latest is None:
            return
        now = time.monotonic()
        live = self.usable()
        data = self.latest
        message = self.State()
        stamp = message.received_time
        stamp.sec, stamp.nanosec = divmod(round(data['time_s']*1e9), 10**9)
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.publication_time_available = True
        message.received_time_available = True
        message.capture_id = self.capture_id
        message.response_sequence = data['sequence']
        self.publication_sequence += 1
        message.publication_sequence = self.publication_sequence
        message.response_available = True
        message.response_age_s = max(0., now-self.received)
        message.response_recent = message.connected = live
        message.transport_fault = self.session.faulted and not live
        message.fault_reason = self.session.reason if message.transport_fault else ''
        message.native_width_m = self.adapter.config.aperture(self.observation['position'])
        message.busy = self.observation['mode'] in ('moving', 'apply_contact')
        message.grip_detected = self.observation['mode'] == 'contact_hold'
        message.mechanics_usable = live and not self.session.faulted
        message.collector_version = 'isaac-rg2ft-2'
        message.messages_version = '1'
        message.poll_period_ms = 7
        message.freshness_timeout_ms = 100
        message.response_stale_timeout_ms = 100
        for side in ('left', 'right'):
            src = data[side]
            ft = getattr(message, side+'_force_torque')
            prox = getattr(message, side+'_proximity')
            ft.force_n = [v-b for v, b in zip(src['force_n'], self.bias[side][:3])]
            ft.torque_nm = [v-b for v, b in zip(src['torque_nm'], self.bias[side][3:])]
            prox.distance_m = src['distance_m'] - self.offsets[side]
            for channel, health, valid in (('wrench', ft.health, src['wrench_valid']),
                                           ('proximity', prox.health, src['proximity_valid'])):
                health.observed = True
                health.valid = valid
                health.warning = src['warning'] if health is ft.health else False
                health.timed_out = not live
                health.source_token = data['sequence'] % 65536
                health.token_observation = self.token_observation if new_sample else health.UNCHANGED
                health.fresh_at_receipt = valid
                count, accepted_at = self.accepted[side][channel]
                health.last_change_age_available = self.last_change_at is not None
                health.last_change_age_s = now-self.last_change_at if self.last_change_at is not None else math.nan
                health.accepted_update_age_available = accepted_at is not None
                health.accepted_update_age_s = now-accepted_at if accepted_at is not None else math.nan
                health.usable = live and valid
                health.observed_accepted_update_count = count
            if ft.health.usable and new_sample:
                wrench = self.Wrench()
                wrench.header.stamp = stamp
                wrench.header.frame_id = src['frame_id']
                wrench.wrench.force.x, wrench.wrench.force.y, wrench.wrench.force.z = ft.force_n
                wrench.wrench.torque.x, wrench.wrench.torque.y, wrench.wrench.torque.z = ft.torque_nm
                self.wrenches[side].publish(wrench)
        self.publisher.publish(message)
        settings = self.Settings()
        settings.header = message.header
        settings.capture_id = self.capture_id
        settings.available = live
        settings.readback_age_s = message.response_age_s
        settings.left_proximity_offset_m = self.offsets['left']
        settings.right_proximity_offset_m = self.offsets['right']
        settings.write_enabled = self.enable_settings
        self.settings_publisher.publish(settings)
        self.last_publish = now
