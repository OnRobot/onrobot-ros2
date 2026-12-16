#!/usr/bin/env python3
"""Run standard 2FG or rubber RG conventional control in Isaac Sim 6.2 / PhysX.

Source ROS and the installed OnRobot packages before starting Isaac's python.sh.
The native controller and canonical assets are installed from the asset package.
"""
import argparse
import asyncio
import math
import sys

from conventional_sim_session import ConventionalSimSession, model_limits, selected_configuration, validate_native_config
from isaac_model_contract import default_asset


class BridgeInitializationError(RuntimeError):
    """Initialization and rollback failed; retry cleanup with ``bridge.close()``."""

    def __init__(self, message, bridge):
        super().__init__(message)
        self.bridge = bridge


class RosConventionalBridge:
    """Own one controller and its ROS entities on a caller-owned node.

    Queue ROS packets; the native observation callback alone applies them.
    Call from the application thread with a single-threaded ROS executor.
    Closing the bridge leaves the caller's node and other entities intact.
    """

    def __init__(self, node, controller, *, model="2fg7", configuration=None, timeout=.25, publish_clock=True):
        from onrobot_gripper_msgs.msg import ConventionalSimCommand, ConventionalSimState
        from rosgraph_msgs.msg import Clock
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        import omni.timeline
        self.node, self.controller = node, controller
        self._closed = False
        self.State, self.Clock = ConventionalSimState, Clock
        self.session = ConventionalSimSession(controller, model=model, configuration=configuration, timeout=timeout)
        from bridge_watchdog_diagnostics import BridgeWatchdogDiagnostics
        self.watchdog_diagnostics = self.publisher = self.clock_publisher = None
        self.subscription = self.timeline_subscription = self.update_subscription = None
        try:
            self.watchdog_diagnostics = BridgeWatchdogDiagnostics(
                node, self.session.watchdog_diagnostics, timeout)
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self.publisher = node.create_publisher(ConventionalSimState, 'isaac_conventional_states', qos)
            self.clock_publisher = node.create_publisher(Clock, '/clock', qos) if publish_clock else None
            self.subscription = node.create_subscription(
                ConventionalSimCommand, 'isaac_conventional_commands', self.session.receive, qos)
            timeline = omni.timeline.get_timeline_interface()
            self.timeline_subscription = timeline.get_timeline_event_stream().create_subscription_to_pop(
                lambda event: self.session.interrupt('Physics paused or stopped; request recovery')
                if not self._closed and event.type in (int(omni.timeline.TimelineEventType.PAUSE),
                                                      int(omni.timeline.TimelineEventType.STOP)) else None,
                name='OnRobot conventional ROS session')
            # Runs on the application owner even while physics is paused. No worker
            # thread writes a drive. A stalled application checks the lease in step
            # before applying the next drive output when it resumes.
            import omni.kit.app
            self.update_subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
                lambda event: self.service(), name='OnRobot conventional lease')
            controller.on_observation = self.publish_sample
            if hasattr(controller, 'before_step'):
                controller.before_step = self.session.service
        except Exception as initial_error:
            try:
                self.close()
            except Exception as cleanup_error:
                raise BridgeInitializationError(
                    f'{initial_error}; bridge cleanup needs retry: {cleanup_error}', self) from initial_error
            raise

    def service(self):
        if not self._closed:
            self.session.service()

    def publish_sample(self, sample):
        if self._closed:
            return
        values = self.session.step(sample)
        state = self.State(**values)
        state.header.stamp.sec, state.header.stamp.nanosec = divmod(round(sample['time_s']*1e9), 10**9)
        self.publisher.publish(state)
        if self.clock_publisher is not None:
            clock = self.Clock()
            clock.clock = state.header.stamp
            self.clock_publisher.publish(clock)

    def close(self):
        if not self._closed:
            self._closed = True
            self.session.interrupt('ROS bridge closed')
        self.controller.on_observation = None
        if hasattr(self.controller, 'before_step'):
            self.controller.before_step = None
        errors = []
        for name, release in (
                ('watchdog_diagnostics', lambda item: item.close()),
                ('timeline_subscription', lambda item: item.unsubscribe()),
                ('update_subscription', lambda item: item.unsubscribe()),
                ('subscription', self.node.destroy_subscription),
                ('publisher', self.node.destroy_publisher),
                ('clock_publisher', self.node.destroy_publisher)):
            item = getattr(self, name)
            if item is not None:
                try:
                    release(item)
                    setattr(self, name, None)
                except Exception as error:
                    errors.append(f'{name}: {error}')
        # The native controller retains its guards if drive restoration fails.
        # Keep cleanup retryable even after the ROS entities have been removed.
        try:
            errors.extend(self.controller.close())
        except Exception as error:
            errors.append(str(error))
        if errors:
            raise RuntimeError('; '.join(errors))


def preflight_rg_x(model, repository, controller, create_scene):
    """Verify the selected X assembly and controller before creating a scene."""
    import inspect
    from rg_configuration import assembly_asset
    from rg_scene import scene_config
    if 'fingertip' not in inspect.signature(create_scene).parameters:
        raise ValueError('RG X tips require a scene helper with fingertip selection')
    fingertip = model_limits(model, 'x_rg').native_assembly
    asset = assembly_asset(model, fingertip=fingertip, repository=repository)
    # scene_config composes the assembly and checks it against config_for_assembly.
    config = scene_config(asset, model=model, fingertip=fingertip)
    validate_native_config(model, config, 'x_rg')
    probe = controller('/Gripper', '/Gripper/Geometry/left_finger_tip_link/ControllerContact',
                       config=config, on_observation=None)
    if getattr(probe, 'joint_limits', None) != (config.joint_lower_rad, config.joint_upper_rad):
        raise ValueError('RG X tips require a controller with the selected joint stops')
    return asset, config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', choices=('2fg7', '2fg14', 'rg2', 'rg6'), default='2fg7')
    parser.add_argument('--mounting', choices=('inward', 'outward'),
                        help='Standard fingertip mounting. Defaults to outward for 2FG and inward for RG.')
    parser.add_argument('--namespace', default='')
    parser.add_argument('--fingertip', choices=('standard_silicone', 'standard_aluminum', 'standard_rubber', 'x_rubber'))
    parser.add_argument('--no-clock', action='store_true',
                        help='Use another clock publisher in the same simulation scene. Independent scenes require separate ROS_DOMAIN_ID values.')
    parser.add_argument('--physics-rate', type=int, choices=(60, 120, 240), default=240)
    parser.add_argument('--timeout', type=float, default=.25)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--no-robot-side-qc', action='store_true',
                        help='Remove the robot-side Quick Changer from the simulation')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or not .02 <= args.timeout <= 2:
        parser.error('timeout must be 0.02-2 seconds and match the ROS feedback timeout')
    rg = args.model.startswith('rg')
    try:
        configuration = selected_configuration(args.model, args.mounting, args.fingertip)
    except ValueError as error:
        parser.error(str(error))
    assembly = model_limits(args.model, configuration).native_assembly
    if args.model == 'rg6' and args.physics_rate < 120:
        parser.error('RG6 control requires at least 120 Hz; use 240 Hz')
    # Resolve local dependencies before creating a simulator scene.
    asset = default_asset(args.model)
    tools = asset.parents[3] / 'tools'
    required = ('isaac_gripper_runtime.py', 'isaac_two_finger_controller.py',
                'two_finger_controller.py', 'two_finger_configuration.py',
                'two_finger_scene.py', 'preview_lighting.py')
    if rg:
        required = ('isaac_gripper_runtime.py', 'isaac_rg_controller.py',
                    'rg_controller.py', 'rg_scene.py', 'preview_lighting.py')
    if configuration == 'x_rg':
        required += ('rg_configuration.py',)
    missing = [name for name in required if not (tools / name).is_file()]
    if missing:
        parser.error('Conventional ' + args.model.upper() + ' controller tools are missing: ' + ', '.join(missing) +
                     '. Rebuild onrobot_gripper_isaac with an asset release containing these tools. '
                     'The default joint-drive bridge remains available.')
    sys.path.insert(0, str(tools))
    # Older compatible assets may omit model selection. Reject opt-in before
    # SimulationApp or create_scene can replace a stage.
    import inspect
    scene_args = dict(model=args.model, dt=1/args.physics_rate, with_block=False)
    if args.no_robot_side_qc:
        scene_args['robot_side_qc'] = False
    try:
        if rg:
            from isaac_rg_controller import IsaacRgController as Controller
            from rg_scene import create_scene
            from rg_controller import Config
            if configuration == 'x_rg':
                asset, config = preflight_rg_x(args.model, tools.parent, Controller, create_scene)
                scene_args['fingertip'] = assembly
            else:
                config = Config(model=args.model)
            controller_args = dict(config=config, on_observation=None)
        else:
            from isaac_two_finger_controller import IsaacTwoFingerController as Controller
            from two_finger_scene import create_scene
            controller_args = dict(model=args.model)
            if assembly:
                from two_finger_configuration import assembly_asset, config_for_assembly
                from two_finger_scene import validate_scene_asset
                if any('assembly' not in inspect.signature(helper).parameters
                       for helper in (Controller, create_scene)):
                    raise ValueError('The native controller and scene must support explicit assembly selection')
                asset = assembly_asset(args.model, assembly=assembly)
                if not asset.is_file():
                    raise ValueError(f'Missing {assembly} assembly: {asset}')
                config = config_for_assembly(args.model, assembly=assembly)
                validate_scene_asset(asset, model=args.model, assembly=assembly)
                scene_args['assembly'] = assembly
                controller_args['assembly'] = assembly
            else:
                from two_finger_controller import Config
                config = Config.for_model(args.model)
            controller_args['config'] = config
        validate_native_config(args.model, config, configuration)
        articulation = '/Gripper' if rg else '/Gripper/Physics/root_joint'
        sensor = '/Gripper/Geometry/' + ('left_finger_tip_link' if rg else 'left_fingertip_link') + '/ControllerContact'
        inspect.signature(Controller).bind(articulation, sensor, **controller_args)
        inspect.signature(create_scene).bind(asset, **scene_args)
        if args.no_robot_side_qc:
            if rg:
                from rg_scene import scene_config
                scene_config(asset, model=args.model, robot_side_qc=False,
                             fingertip=scene_args.get('fingertip', 'standard_rubber'))
            else:
                from two_finger_scene import validate_scene_asset
                validate_scene_asset(asset, model=args.model,
                                     assembly=assembly or 'outward_standard_silicone',
                                     robot_side_qc=False)
    except (ImportError, AttributeError, TypeError, ValueError, RuntimeError) as error:
        parser.error(f'Conventional {args.model.upper()} controller helpers are unsupported: {error}. '
                     'Rebuild with compatible model-aware asset tools.')
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': not args.gui})
    node = context = executor = controller = bridge = None
    try:
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        import omni.timeline
        from isaac_runtime_compat import enable_extension
        enable_extension('isaacsim.ros2.bridge')
        job = asyncio.ensure_future(create_scene(asset, **scene_args))
        while not job.done():
            app.update()
        scene_result = job.result()
        if rg:
            config, _ = scene_result
            # Verify the composed float USD limit, not just Python defaults.
            validate_native_config(args.model, config, configuration)
            controller_args['config'] = config
        omni.timeline.get_timeline_interface().play()
        app.update()
        app.update()
        controller = Controller(articulation, sensor, **controller_args).start()
        context = Context()
        context.init()
        node = rclpy.create_node('onrobot_conventional_isaac_bridge', namespace=args.namespace, context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        bridge = RosConventionalBridge(node, controller, model=args.model, configuration=configuration, timeout=args.timeout,
                                       publish_clock=not args.no_clock)
        while app.is_running():
            for _ in range(8):
                executor.spin_once(timeout_sec=0.)
            # Check before app.update can advance physics after a host stall.
            # Queued ROS packets cannot renew an expired lease before this check.
            bridge.session.service()
            app.update()
            if controller.closed:
                raise RuntimeError('Physics stopped. Restart the bridge, then request ROS recovery.')
    finally:
        try:
            if bridge is not None:
                bridge.close()
            elif controller is not None:
                controller.close()
        finally:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
            if context is not None:
                context.shutdown()
            app.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
