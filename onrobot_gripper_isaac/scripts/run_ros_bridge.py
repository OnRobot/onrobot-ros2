#!/usr/bin/env python3
"""Expose an OnRobot gripper's physical joint through the Isaac ROS bridge."""

import argparse
import json
import math
from pathlib import Path
import sys
import time
from uuid import uuid4

from isaac_model_contract import articulation_path
from isaac_model_contract import default_asset
from isaac_model_contract import driven_joint
from isaac_model_contract import load_contract
from isaac_model_contract import SUPPORTED_MODELS
from isaac_model_contract import validate_composed_interface

from isaac_runtime_compat import configure_standalone_physics
from isaac_runtime_compat import configure_standalone_view
from isaac_runtime_compat import enable_extension
from isaac_runtime_compat import is_stage_loading
from isaac_runtime_compat import play
from isaac_runtime_compat import set_position_target
from isaac_runtime_compat import setup_simulation
from isaac_runtime_compat import stop


def _topic(namespace: str, name: str) -> str:
    namespace = namespace.strip('/')
    return f'{namespace}/{name}' if namespace else name


class JointCommands:
    """Apply one joint's ROS targets and confirm holds after physics advances."""

    def __init__(self, driven_index, joint_name, command_timeout, *,
                 legacy_joint_commands=False):
        self.driven_index = driven_index
        self.joint_name = joint_name
        self.command_timeout = command_timeout
        self.legacy_joint_commands = legacy_joint_commands
        self.watchdog_stops = 0
        self.last_watchdog_reason = ''
        self.watchdog_active = False
        self.last_update = None
        self.playing = True
        self.command_writer = None
        self.writer_available = True
        self.session_timeout = max(.25, command_timeout)
        self.reset()

    def reset(self):
        self.retire_session()
        self.physics_at = None
        self.active_mode = None
        self.watchdog_hold = None
        self.hold_pending = True

    def retire_session(self):
        self.epoch = (uuid4().int >> 64) or 1
        self.client_id = 0
        self.stop_id = 0
        self.pending = None
        self.stop_pending = False
        self.installed_hold = self.applied_hold = None
        self.last_packet = self.last_velocity_command = None

    def prepare_step(self, playing, simulation_reset=False, command_writers=None):
        writer_changed = False
        if command_writers is not None:
            writer = command_writers[0] if len(command_writers) == 1 else None
            writer_changed = self.command_writer is not None and writer != self.command_writer
            self.command_writer = writer
            self.writer_available = writer is not None
        now = time.monotonic()
        if (writer_changed or simulation_reset or (self.playing and not playing) or
                (self.physics_at is not None and
                 now - self.physics_at > self.session_timeout)):
            if self.velocity_timed_out(now):
                self.record_velocity_timeout()
            self.reset()
        elif self.last_packet is not None and now - self.last_packet > self.session_timeout:
            if self.velocity_timed_out(now):
                self.record_velocity_timeout()
            self.retire_session()
            # The velocity watchdog may already have installed a hold while
            # physics kept running. Expiring its command lease cannot move it.
            self.hold_pending = self.watchdog_hold is None
        self.playing = playing

    def receive_drive(self, message):
        if (self.legacy_joint_commands or not self.playing or not self.writer_available or
                message.joint_name != self.joint_name or message.epoch != self.epoch or
                not message.client_id or (self.client_id and message.client_id != self.client_id) or
                not message.stop_id):
            return
        # Stop and targets share one reliable depth-one writer. The adapter
        # sends only the same Stop until its token is acknowledged.
        if message.operation == message.STOP:
            if (not math.isnan(message.position) or not math.isnan(message.velocity) or
                    message.stop_id < self.stop_id):
                return
            self.last_packet = time.monotonic()
            if message.stop_id > self.stop_id:
                # The same writer can rebind after idle expiry using the
                # watchdog hold that is already installed in the drive.
                self.installed_hold = self.watchdog_hold if self.stop_id == 0 else None
                self.stop_pending = self.installed_hold is None
                if self.stop_pending:
                    self.watchdog_hold = None
                self.client_id = message.client_id
                self.stop_id = message.stop_id
                self.pending = None
                self.last_velocity_command = None
                self.watchdog_active = False
                self.applied_hold = None
            return
        if (message.operation == message.TARGET and self.applied_hold is not None and
                message.stop_id == self.stop_id and
                self.queue_target(message.position, message.velocity)):
            self.last_packet = time.monotonic()

    def receive_legacy(self, message):
        if not self.legacy_joint_commands or not self.playing or not self.writer_available:
            return
        try:
            index = message.name.index(self.joint_name)
        except ValueError:
            return
        position = message.position[index] if index < len(message.position) else math.nan
        velocity = message.velocity[index] if index < len(message.velocity) else math.nan
        self.queue_target(position, velocity)

    def queue_target(self, position, velocity):
        if math.isfinite(position):
            self.pending = ('position', position)
            self.last_velocity_command = None
        elif math.isfinite(velocity):
            self.pending = ('velocity', velocity)
            self.last_velocity_command = time.monotonic()
        else:
            return False
        self.watchdog_active = False
        self.watchdog_hold = None
        return True

    def hold(self, articulation, indices):
        positions = articulation.get_dof_positions(dof_indices=indices)
        hold = float(positions.numpy()[0, 0])
        if not math.isfinite(hold):
            raise RuntimeError('Cannot hold an invalid simulated joint position')
        articulation.switch_dof_control_mode('position', dof_indices=indices)
        set_position_target(articulation, hold, dof_indices=indices)
        self.active_mode = 'position'
        self.last_velocity_command = None
        return hold

    def velocity_timed_out(self, now):
        return (self.active_mode == 'velocity' and
                self.last_velocity_command is not None and
                now - self.last_velocity_command > self.command_timeout)

    def record_velocity_timeout(self):
        if not self.watchdog_active:
            self.watchdog_stops += 1
            self.last_watchdog_reason = 'Velocity command stream timed out'
            self.watchdog_active = True

    def update(self, articulation):
        if not self.playing:
            return
        indices = [self.driven_index]
        if self.stop_pending or self.hold_pending:
            was_driving_velocity = self.active_mode == 'velocity'
            hold = self.hold(articulation, indices)
            if self.stop_pending:
                self.installed_hold = hold
            elif was_driving_velocity:
                # The command and session leases can expire in the same step.
                self.watchdog_hold = hold
            self.stop_pending = self.hold_pending = False
        if self.pending is not None:
            mode, target = self.pending
            self.pending = None
            if mode != self.active_mode:
                articulation.switch_dof_control_mode(mode, dof_indices=indices)
                self.active_mode = mode
            if mode == 'position':
                set_position_target(articulation, target, dof_indices=indices)
            else:
                articulation.set_dof_velocity_targets(target, dof_indices=indices)
        if self.velocity_timed_out(time.monotonic()):
            self.record_velocity_timeout()
            self.watchdog_hold = self.hold(articulation, indices)
        self.last_update = time.monotonic()

    def finish_step(self, advanced):
        if not self.playing or not advanced:
            return None
        self.physics_at = time.monotonic()
        if self.legacy_joint_commands:
            return None
        if self.installed_hold is not None:
            self.applied_hold = self.installed_hold
            self.installed_hold = None
        if self.applied_hold is None:
            return self.epoch, 0, 0, math.nan
        return self.epoch, self.client_id, self.stop_id, self.applied_hold

    def watchdog_diagnostics(self):
        """Describe this bridge's velocity timeout independently of ROS and SDK."""
        return dict(bridge_watchdog_stops=self.watchdog_stops,
                    last_watchdog_reason=self.last_watchdog_reason,
                    watchdog_active=self.watchdog_active, faulted=False, reason='',
                    bridge_update_age_s=None if self.last_update is None else
                    max(0., time.monotonic()-self.last_update))


def create_ros_graph(root_path, state_topic, clock_topic='clock'):
    """Publish measured physical joints and the global simulation clock."""
    import omni.graph.core as og
    import usdrt.Sdf

    og.Controller.edit(
        {'graph_path': '/OnRobotROSBridge',
         'evaluator_name': 'execution'},
        {
            og.Controller.Keys.CREATE_NODES: [
                ('OnPlaybackTick', 'omni.graph.action.OnPlaybackTick'),
                (
                    'ReadSimTime',
                    'isaacsim.core.nodes.IsaacReadSimulationTime',
                ),
                (
                    'ReadJointState',
                    'isaacsim.sensors.physics.IsaacReadJointState',
                ),
                ('Context', 'isaacsim.ros2.bridge.ROS2Context'),
                (
                    'PublishJointState',
                    'isaacsim.ros2.bridge.ROS2PublishJointState',
                ),
                (
                    'PublishClock',
                    'isaacsim.ros2.bridge.ROS2PublishClock',
                ),
            ],
            og.Controller.Keys.CONNECT: [
                (
                    'OnPlaybackTick.outputs:tick',
                    'ReadJointState.inputs:execIn',
                ),
                (
                    'ReadJointState.outputs:execOut',
                    'PublishJointState.inputs:execIn',
                ),
                (
                    'ReadJointState.outputs:jointNames',
                    'PublishJointState.inputs:jointNames',
                ),
                (
                    'ReadJointState.outputs:jointPositions',
                    'PublishJointState.inputs:jointPositions',
                ),
                (
                    'ReadJointState.outputs:jointVelocities',
                    'PublishJointState.inputs:jointVelocities',
                ),
                (
                    'ReadJointState.outputs:jointEfforts',
                    'PublishJointState.inputs:jointEfforts',
                ),
                (
                    'ReadJointState.outputs:jointDofTypes',
                    'PublishJointState.inputs:jointDofTypes',
                ),
                (
                    'ReadJointState.outputs:stageMetersPerUnit',
                    'PublishJointState.inputs:stageMetersPerUnit',
                ),
                (
                    'ReadJointState.outputs:sensorTime',
                    'PublishJointState.inputs:sensorTime',
                ),
                (
                    'OnPlaybackTick.outputs:tick',
                    'PublishClock.inputs:execIn',
                ),
                (
                    'Context.outputs:context',
                    'PublishJointState.inputs:context',
                ),
                ('Context.outputs:context', 'PublishClock.inputs:context'),
                (
                    'ReadSimTime.outputs:simulationTime',
                    'PublishClock.inputs:timeStamp',
                ),
            ],
            og.Controller.Keys.SET_VALUES: [
                (
                    'ReadJointState.inputs:prim',
                    [usdrt.Sdf.Path(root_path)],
                ),
                ('PublishJointState.inputs:topicName', state_topic),
                ('PublishClock.inputs:topicName', clock_topic),
            ],
        })


def main() -> int:
    """Load the asset, create its ROS Action Graph, and run simulation."""
    from isaacsim import SimulationApp

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', choices=SUPPORTED_MODELS, required=True)
    parser.add_argument('--asset', type=Path)
    parser.add_argument('--namespace', default='')
    parser.add_argument('--physics-dt', type=float, default=1.0 / 120.0)
    parser.add_argument('--command-timeout', type=float, default=0.1)
    parser.add_argument('--test-steps', type=int, default=0)
    parser.add_argument('--ready-output', type=Path)
    parser.add_argument(
        '--legacy-joint-commands', action='store_true',
        help='Use direct JointState targeting in place of the ordered drive session')
    parser.add_argument(
        '--gui', action='store_true',
        help='Open the Isaac Sim editor window while the bridge runs')
    args, _ = parser.parse_known_args()
    contract = load_contract(args.model)
    if args.asset is None:
        args.asset = default_asset(args.model)
    root_path = articulation_path(contract)
    joint_name = driven_joint(contract)

    status = {
        'model': args.model,
        'asset': str(args.asset.resolve()),
        'status': 'failed',
    }
    app = None
    command_node = None
    command_subscription = None
    timeline_subscription = None
    watchdog_diagnostics = None
    rclpy_module = None
    exit_code = 0
    try:
        launch_config = {
            'headless': not args.gui,
            'width': 1280,
            'height': 720,
        }
        if args.gui:
            launch_config['renderer'] = 'RaytracedLighting'
        app = SimulationApp(launch_config)

        import omni.usd
        import omni.timeline
        import rclpy
        from isaacsim.core.experimental.prims import Articulation
        from isaacsim.core.simulation_manager import SimulationManager
        from isaacsim.core.version import get_version
        from rclpy.duration import Duration
        from rclpy.qos import QoSProfile

        rclpy_module = rclpy

        status['isaac_sim_version'] = get_version()[0]
        if not args.asset.is_file():
            raise RuntimeError(f'asset does not exist: {args.asset}')
        if (args.physics_dt <= 0.0 or args.command_timeout <= 0.0 or
                args.test_steps < 0):
            raise RuntimeError(
                'physics dt and command timeout must be positive and test '
                'steps non-negative')

        enable_extension('isaacsim.ros2.bridge')
        app.update()
        if not omni.usd.get_context().open_stage(str(args.asset.resolve())):
            raise RuntimeError(f'Isaac Sim could not open {args.asset}')
        app.update()
        app.update()
        while is_stage_loading():
            app.update()

        validate_composed_interface(omni.usd.get_context().get_stage(), contract)
        if args.gui:
            configure_standalone_view(
                omni.usd.get_context().get_stage(),
                '/' + contract['usd']['default_prim'].lstrip('/'))

        state_topic = _topic(args.namespace, 'isaac_joint_states')
        command_topic = _topic(args.namespace, 'isaac_joint_commands')
        # ROS simulation time is a graph-wide clock, not an instance-local
        # gripper topic. Namespacing it would leave use_sim_time nodes waiting
        # on /clock while the bridge publishes elsewhere.
        clock_topic = 'clock'
        create_ros_graph(root_path, state_topic, clock_topic)

        configure_standalone_physics(omni.usd.get_context().get_stage(), args.model)
        setup_simulation(
            SimulationManager, dt=args.physics_dt, device='cpu')
        articulation = Articulation(root_path)

        # Initialize PhysX before reading DOF metadata. Before playback,
        # Isaac's USD fallback cannot infer the type of an undriven mimic DOF.
        play()
        app.update()

        if joint_name not in articulation.dof_names:
            raise RuntimeError(
                f'{joint_name} missing from runtime DOFs: '
                f'{articulation.dof_names}')
        driven_index = articulation.dof_names.index(joint_name)

        # Isaac's standard JointState subscriber retains its last velocity
        # target indefinitely. Handle this single driven DOF explicitly so a
        # stopped ROS process cannot leave the simulated gripper moving.
        rclpy.init()
        command_node = rclpy.create_node(
            f'onrobot_{args.model}_isaac_commands')
        commands = JointCommands(driven_index, joint_name, args.command_timeout,
                                 legacy_joint_commands=args.legacy_joint_commands)
        from bridge_watchdog_diagnostics import BridgeWatchdogDiagnostics
        watchdog_diagnostics = BridgeWatchdogDiagnostics(
            command_node, commands.watchdog_diagnostics, args.command_timeout,
            topic=_topic(args.namespace, 'diagnostics'),
            name='/' + _topic(args.namespace, command_node.get_name()) + '/bridge_watchdog')
        stop_state = None
        if args.legacy_joint_commands:
            from sensor_msgs.msg import JointState

            command_subscription = command_node.create_subscription(
                JointState, command_topic, commands.receive_legacy, 1)
            drive_type = 'sensor_msgs/msg/JointState'
        else:
            from onrobot_gripper_msgs.msg import IsaacJointDriveCommand, IsaacJointDriveStopState

            drive_topic = command_topic + '/drive'
            stop_state_topic = command_topic + '/stop_state'
            command_subscription = command_node.create_subscription(
                IsaacJointDriveCommand, drive_topic, commands.receive_drive, 1)
            stop_state = command_node.create_publisher(
                IsaacJointDriveStopState, stop_state_topic,
                QoSProfile(depth=1, lifespan=Duration(seconds=commands.session_timeout)))
            drive_type = 'onrobot_gripper_msgs/msg/IsaacJointDriveCommand'
            status.update(drive_topic=drive_topic, stop_state_topic=stop_state_topic)
        timeline = omni.timeline.get_timeline_interface()
        interruptions = {int(omni.timeline.TimelineEventType.PAUSE),
                         int(omni.timeline.TimelineEventType.STOP)}

        def timeline_event(event):
            if event.type in interruptions:
                commands.prepare_step(False)

        timeline_subscription = timeline.get_timeline_event_stream().create_subscription_to_pop(
            timeline_event, name='OnRobot joint-drive ROS session')

        status.update({
            'status': 'ready',
            'command_topic': command_topic,
            'legacy_joint_commands': args.legacy_joint_commands,
            'state_topic': state_topic,
            'clock_topic': clock_topic,
            'physical_joint': joint_name,
            'articulation_path': root_path,
            'velocity_watchdog_s': args.command_timeout,
            'gui': args.gui,
        })
        if args.ready_output:
            args.ready_output.parent.mkdir(parents=True, exist_ok=True)
            args.ready_output.write_text(
                json.dumps(status, indent=2, sort_keys=True) + '\n',
                encoding='utf-8')
        print(json.dumps(status, indent=2, sort_keys=True), flush=True)

        steps = 0
        physics_time = SimulationManager.get_simulation_time()
        while app.is_running():
            before = SimulationManager.get_simulation_time()
            writers = [info.endpoint_gid for info in command_node.get_publishers_info_by_topic(
                command_subscription.topic_name) if info.topic_type == drive_type]
            commands.prepare_step(timeline.is_playing(), before < physics_time, writers)
            rclpy.spin_once(command_node, timeout_sec=0.0)
            commands.update(articulation)
            app.update()
            physics_time = SimulationManager.get_simulation_time()
            commands.prepare_step(timeline.is_playing(), physics_time < before)
            status_sample = commands.finish_step(physics_time > before)
            if stop_state is not None and status_sample is not None:
                epoch, client_id, stop_id, hold_position = status_sample
                stop_state.publish(IsaacJointDriveStopState(
                    joint_name=joint_name, epoch=epoch, client_id=client_id,
                    stop_id=stop_id, hold_position=hold_position))
            steps += 1
            if args.test_steps and steps >= args.test_steps:
                break
    except Exception as error:
        status['status'] = 'failed'
        status['error'] = f'{type(error).__name__}: {error}'
        print(
            json.dumps(status, indent=2, sort_keys=True),
            file=sys.stderr, flush=True)
        exit_code = 1
    finally:
        if timeline_subscription is not None:
            try:
                timeline_subscription.unsubscribe()
            except Exception:
                pass
        if args.ready_output:
            args.ready_output.parent.mkdir(parents=True, exist_ok=True)
            args.ready_output.write_text(
                json.dumps(status, indent=2, sort_keys=True) + '\n',
                encoding='utf-8')
        if command_node is not None:
            try:
                if watchdog_diagnostics is not None:
                    watchdog_diagnostics.close()
                if command_subscription is not None:
                    command_node.destroy_subscription(command_subscription)
                command_node.destroy_node()
            except Exception:
                pass
        if rclpy_module is not None:
            try:
                if rclpy_module.ok():
                    rclpy_module.shutdown()
            except Exception:
                pass
        if app is not None:
            try:
                stop()
            except Exception:
                pass
            app.close(exit_code=exit_code)
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
