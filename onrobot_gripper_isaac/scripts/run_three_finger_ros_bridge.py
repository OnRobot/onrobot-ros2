#!/usr/bin/env python3
"""Run the 3FG15/3FG25 Move-only ROS bridge in Isaac Sim 6.2.

Run with Isaac Sim's python.sh after sourcing the built ROS workspace. Select
matching stock fingers in this command and the ROS showcase launch.
"""
import argparse
import math
from pathlib import Path
import sys

from three_finger_sim_session import ThreeFingerSimSession
from isaac_model_contract import evaluation_three_finger_asset


def create_scene(stage, asset, configuration):
    """Reference the canonical asset and select its stock assembly before Play."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    from preview_lighting import add_preview_lighting
    from omni.kit.viewport.utility import get_active_viewport
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, 'Z')
    stage.SetTimeCodesPerSecond(120.)
    stage.SetEndTimeCode(1000000.)
    tool = stage.DefinePrim('/Gripper', 'Xform')
    tool.GetReferences().AddReference(str(Path(asset).resolve()))
    for name, value in [('FingerPosition', str(configuration['fingertip_position'])),
                        ('Fingertips', configuration['fingertip_material'])]:
        variant = tool.GetVariantSet(name)
        if value not in variant.GetVariantNames():
            raise RuntimeError(f'The asset does not contain {name}={value}')
        variant.SetVariantSelection(value)
    if stage.GetCompositionErrors():
        raise RuntimeError('The 3FG asset layers could not be loaded')
    joint = UsdPhysics.RevoluteJoint.Get(stage, '/Gripper/Physics/finger_angle')
    g = configuration['geometry']
    if not joint or (abs(math.radians(joint.GetLowerLimitAttr().Get())-
                         g['visual_angle_minimum_rad']) > 1e-5 or
                     abs(math.radians(joint.GetUpperLimitAttr().Get())-
                         g['visual_angle_maximum_rad']) > 1e-5):
        raise RuntimeError('The selected USD and ROS finger limits differ')
    roots = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(roots) != 1:
        raise RuntimeError('Expected one 3FG articulation')
    UsdPhysics.Scene.Define(stage, '/PhysicsScene').CreateGravityMagnitudeAttr(9.81)
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeWorldBound(tool).ComputeAlignedRange()
    center, radius = bounds.GetMidpoint(), bounds.GetSize().GetLength()*.5
    add_preview_lighting(stage, center, radius)
    camera = UsdGeom.Camera.Define(stage, '/Viewer/Camera')
    camera.CreateClippingRangeAttr(Gf.Vec2f(.001, 100.))
    camera.CreateFocalLengthAttr(50.)
    eye = center + Gf.Vec3d(1.4, -2., -.9).GetNormalized()*radius*5.4
    UsdGeom.Xformable(camera).MakeMatrixXform().Set(
        Gf.Matrix4d().SetLookAt(eye, center, Gf.Vec3d(0, 0, -1)).GetInverse())
    viewport = get_active_viewport()
    if viewport is not None:
        viewport.camera_path = str(camera.GetPath())
        viewport.fill_frame, viewport.resolution = False, (960, 800)
    return str(roots[0].GetPath())


class RosThreeFingerBridge:
    """Publish native samples and queue ROS requests on one owned articulation."""

    def __init__(self, node, controller, configuration, *, timeout=.25):
        from onrobot_gripper_msgs.msg import ThreeFingerSimCommand, ThreeFingerSimState
        from rosgraph_msgs.msg import Clock
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        self.node, self.controller = node, controller
        self.State, self.Clock = ThreeFingerSimState, Clock
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.publisher = node.create_publisher(ThreeFingerSimState, 'isaac_three_finger_states', qos)
        self.clock_publisher = node.create_publisher(Clock, '/clock', qos)
        g = configuration['geometry']
        identity = f"{configuration['fingertip_position']}:{configuration['fingertip_material']}"
        self.session = ThreeFingerSimSession(
            controller, configuration['model'], identity,
            g['visual_angle_minimum_rad'], g['visual_angle_maximum_rad'], timeout=timeout)
        self.subscription = node.create_subscription(
            ThreeFingerSimCommand, 'isaac_three_finger_commands', self.session.receive, qos)
        import omni.timeline
        timeline = omni.timeline.get_timeline_interface()
        self.timeline_subscription = timeline.get_timeline_event_stream().create_subscription_to_pop(
            lambda event: self.session.interrupt('Physics paused or stopped; request recovery')
            if event.type in (int(omni.timeline.TimelineEventType.PAUSE),
                              int(omni.timeline.TimelineEventType.STOP)) else None,
            name='OnRobot 3FG ROS session')
        self.last_time = controller.last_time

    def publish_sample(self, sample):
        """Called once for each native physics measurement, including idle state."""
        now = sample['time_s']
        dt = now-self.last_time
        values = self.session.step(sample['measured_rad'], sample['velocity_rad_s'],
                                   now, dt, sample['status'])
        state = self.State(**values)
        total_ns = max(0, round(now*1e9))
        state.header.stamp.sec, state.header.stamp.nanosec = divmod(total_ns, 10**9)
        self.publisher.publish(state)
        clock = self.Clock()
        clock.clock = state.header.stamp
        self.clock_publisher.publish(clock)
        self.last_time = now

    def close(self):
        self.timeline_subscription.unsubscribe()
        self.session.interrupt('ROS bridge closed')
        errors = self.controller.close()
        if errors:
            raise RuntimeError('Could not close the gripper controller: ' + '; '.join(errors))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', choices=('3fg15', '3fg25'), required=True)
    parser.add_argument('--finger-position', choices=('auto', '1', '2', '3'), default='auto')
    parser.add_argument('--fingertip', default='auto')
    parser.add_argument('--namespace', default='')
    parser.add_argument('--physics-rate', type=int, default=120)
    parser.add_argument('--timeout', type=float, default=.25)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--test-steps', type=int, default=0,
                        help='Exit after this many application updates; zero runs until closed')
    args = parser.parse_args()
    if not 120 <= args.physics_rate <= 1000 or not math.isfinite(args.timeout) or not 0 < args.timeout <= 2 or args.test_steps < 0:
        parser.error('physics-rate must be 120-1000 Hz, timeout 0-2 s, and test-steps nonnegative')
    try:
        asset = evaluation_three_finger_asset(args.model)
        from onrobot_gripper_description.three_finger_configuration import resolve
        config = resolve(args.model, args.finger_position, args.fingertip)
    except (ImportError, RuntimeError, ValueError) as error:
        parser.error(str(error))
    try:
        from isaac_three_finger_controller import IsaacThreeFingerController
    except ImportError:
        parser.error('Update the Isaac assets and rebuild onrobot_gripper_isaac to install the 3FG Move controller')
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': not args.gui})
    node = context = controller = bridge = executor = None
    try:
        import omni.usd
        import omni.timeline
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from isaacsim.core.simulation_manager import SimulationManager
        from isaac_runtime_compat import enable_extension
        enable_extension('isaacsim.ros2.bridge')
        app.update()
        omni.usd.get_context().new_stage()
        stage = omni.usd.get_context().get_stage()
        articulation = create_scene(stage, asset, config)
        if SimulationManager.get_active_physics_engine() != 'physx':
            if not SimulationManager.switch_physics_engine('physx'):
                raise RuntimeError('This 3FG controller requires PhysX')
        SimulationManager.setup_simulation(dt=1/args.physics_rate, device='cpu')
        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        app.update()
        app.update()
        # The adapter owns motion and publishes measured state on physics steps.
        controller = IsaacThreeFingerController(articulation, model=args.model)
        controller.start()
        context = Context()
        context.init()
        node = rclpy.create_node('onrobot_three_finger_isaac_bridge', namespace=args.namespace, context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        bridge = RosThreeFingerBridge(node, controller, config, timeout=args.timeout)
        controller.on_sample = bridge.publish_sample
        print(f'{args.model.upper()}: Isaac Move-only bridge is ready', flush=True)
        steps = 0
        while app.is_running() and (not args.test_steps or steps < args.test_steps):
            # The ROS controller sends at 100 Hz. Rendering may be slower, so
            # drain a bounded batch instead of servicing one command per frame.
            for _ in range(8):
                executor.spin_once(timeout_sec=0.)
            app.update()
            for _ in range(8):
                executor.spin_once(timeout_sec=0.)
            steps += 1
            if controller.closed:
                raise RuntimeError('Physics stopped. Restart the bridge to create a new session.')
    finally:
        try:
            if bridge is not None:
                bridge.close()
            elif controller is not None:
                errors = controller.close()
                if errors:
                    raise RuntimeError('; '.join(errors))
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
