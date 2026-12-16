#!/usr/bin/env python3
"""Run the canonical RG2-FT controller, fingertip sensors and ROS bridge in Isaac 6.2."""
import argparse
import asyncio
import math
from pathlib import Path
import sys

from isaac_model_contract import rg2ft_asset
from rg2ft_isaac_adapter import Rg2FtIsaacAdapter
from rg2ft_sim_sensors import validate_frame_prefix
from rg2ft_sim_telemetry import Rg2FtSimTelemetry
from run_conventional_ros_bridge import RosConventionalBridge


class Rg2FtRosBridge(RosConventionalBridge):
    def __init__(self, node, adapter, *, timeout=.25, prefix='', enable_settings=False,
                 publish_base_pose=True, publish_clock=True):
        from geometry_msgs.msg import TransformStamped
        from tf2_ros import TransformBroadcaster
        self.Transform = TransformStamped
        self.tf = TransformBroadcaster(node) if publish_base_pose else None
        self.prefix = prefix
        self.telemetry = None
        self.node = node
        self._reported_errors = {}
        super().__init__(node, adapter, model='rg2ft', timeout=timeout, publish_clock=publish_clock)
        self.telemetry = Rg2FtSimTelemetry(node, adapter, self.session,
            prefix=prefix, enable_settings=enable_settings)
        node.get_logger().info(
            'RG2-FT ROS bridge started: namespace=' + node.get_namespace() +
            ', ROS_DOMAIN_ID=' + str(node.context.get_domain_id()) +
            '. IMU status: ' + self.telemetry.imu.status.topic_name)

    def publish_sample(self, sample):
        super().publish_sample(sample)
        if self.tf is not None:
            pose = self.controller.native.art.get_root_transforms().numpy()[0]
            if len(pose) != 7 or not all(math.isfinite(v) for v in pose) or abs(sum(float(v)**2 for v in pose[3:])-1.) > .001:
                raise ValueError('Invalid measured simulation base transform')
            message = self.Transform()
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(round(sample['time_s']*1e9), 10**9)
            message.header.frame_id = 'world'
            message.child_frame_id = self.prefix + 'base_link'
            message.transform.translation.x, message.transform.translation.y, message.transform.translation.z = map(float, pose[:3])
            message.transform.rotation.x, message.transform.rotation.y, message.transform.rotation.z, message.transform.rotation.w = map(float, pose[3:])
            self.tf.sendTransform(message)

    def service(self):
        super().service()
        if self.telemetry is not None:
            self.telemetry.service()
        state = self.controller.native.snapshot()
        for label, error in (('controller', state.get('error')),
                             ('IMU', state.get('imu_error')),
                             ('motion session', self.session.reason if self.session.faulted else None)):
            if error != self._reported_errors.get(label):
                self._reported_errors[label] = error
                if error:
                    self.node.get_logger().warning(f'RG2-FT {label}: {error}')

    def close(self):
        self.controller.on_sensors = None
        self.controller.on_imu = None
        super().close()


def select_mount(stage, asset, included):
    """Apply the mount in the scene session before the controller takes ownership."""
    from pxr import Usd
    tool = stage.GetPrimAtPath('/World/rg2_ft')
    if not tool or stage.GetCompositionErrors():
        raise ValueError('Could not compose the RG2-FT scene')
    if not tool.GetVariantSet('RobotSideQC').GetVariantNames():
        if included:
            return  # Earlier RG2-FT assets contain the normal assembly only.
        raise ValueError('This RG2-FT asset does not support removing the robot-side Quick Changer')
    from tools.quick_changer import select_robot_side_qc
    if tool.GetVariantSet('Physics').GetVariantSelection() not in ('physx', 'mujoco'):
        raise ValueError('The RG2-FT bridge requires a PhysX or MuJoCo physics variant')
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        select_robot_side_qc(tool, included, reference_asset=asset)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', default='')
    parser.add_argument('--no-clock', action='store_true',
                        help='Use another clock publisher in the same simulation scene. Independent scenes require separate ROS_DOMAIN_ID values.')
    parser.add_argument('--frame-prefix', default='', help='TF frame prefix, for example cell/tool/ or arm_')
    parser.add_argument('--engine', choices=('physx', 'newton'), default='physx')
    parser.add_argument('--timeout', type=float, default=.25, help='Wall-clock session timeout, matching isaac_state_timeout_ms')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--no-robot-side-qc', action='store_true',
                        help='Remove the robot-side Quick Changer from the simulation')
    parser.add_argument('--with-workpiece', action='store_true', help='Include the free 0.468 kg block in the supplied scene')
    parser.add_argument('--enable-sensor-settings', action='store_true', help='Permit explicit simulated F/T bias and proximity offset changes')
    parser.add_argument('--no-base-pose', action='store_true', help='Do not publish world to base_link; use when a robot owns that transform')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or not .02 <= args.timeout <= 2.:
        parser.error('timeout must be 0.02-2 seconds')
    try:
        validate_frame_prefix(args.frame_prefix)
    except ValueError as error:
        parser.error(str(error))
    asset = rg2ft_asset()
    repository = asset.parents[3]
    tools = repository/'tools/rg2_ft'
    scene = tools/'scenes'/('rg2_ft_physx.usda' if args.engine == 'physx' else 'rg2_ft_mujoco.usda')
    if not scene.is_file() or not (tools/'exts/onrobot.rg2ft.panel/rg2ft_panel/runtime.py').is_file():
        parser.error('RG2-FT controller tools are missing. Rebuild with the canonical RG2-FT assets.')
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': not args.gui})
    node = context = executor = adapter = bridge = native = None
    try:
        from isaac_runtime_compat import enable_extension
        enable_extension('isaacsim.ros2.bridge')
        if args.engine == 'newton':
            enable_extension('isaacsim.physics.newton')
            enable_extension('isaacsim.physics.newton.tensors')
        import omni.usd
        import omni.timeline
        from isaacsim.core.simulation_manager import SimulationManager as SM
        from pxr import Gf, Usd, UsdGeom
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        job = asyncio.ensure_future(omni.usd.get_context().open_stage_async(str(scene)))
        while not job.done():
            app.update()
        ok, error = job.result()
        if not ok:
            raise RuntimeError(error)
        if not SM.switch_physics_engine(args.engine):
            raise RuntimeError('Could not select the requested physics engine')
        stage = omni.usd.get_context().get_stage()
        sys.path.insert(0, str(repository))
        select_mount(stage, asset, not args.no_robot_side_qc)
        # The scene file and canonical asset remain unchanged on disk.
        if not args.with_workpiece:
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                stage.GetPrimAtPath('/World/Cube_03').SetActive(False)
        sys.path.insert(0, str(tools/'exts/onrobot.rg2ft.panel'))
        from rg2ft_panel.runtime import Controller
        native = Controller()
        native.connect()
        adapter = Rg2FtIsaacAdapter(native)
        context = Context()
        context.init()
        node = rclpy.create_node('onrobot_rg2ft_isaac_bridge', namespace=args.namespace, context=context,
                                parameter_overrides=[Parameter('use_sim_time', value=True)])
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        bridge = Rg2FtRosBridge(node, adapter, timeout=args.timeout, prefix=args.frame_prefix,
            enable_settings=args.enable_sensor_settings, publish_base_pose=not args.no_base_pose,
            publish_clock=not args.no_clock)
        if args.gui:
            from omni.kit.viewport.utility import get_active_viewport
            viewport = get_active_viewport()
            if viewport:
                # Keep the logo and the workpiece in view without modifying
                # the supplied scene file or the articulation's orientation.
                with Usd.EditContext(stage, stage.GetSessionLayer()):
                    camera = UsdGeom.Xformable(stage.GetPrimAtPath('/World/Camera'))
                    camera.GetOrderedXformOps()[0].Set(Gf.Matrix4d().SetLookAt(
                        Gf.Vec3d(.65, 1.10, .60), Gf.Vec3d(0, 0, .30),
                        Gf.Vec3d(0, 0, 1)).GetInverse())
                viewport.camera_path = '/World/Camera'
        omni.timeline.get_timeline_interface().play()
        while app.is_running():
            for _ in range(8):
                executor.spin_once(timeout_sec=0.)
            bridge.service()
            app.update()
    finally:
        try:
            if bridge is not None:
                bridge.close()
            elif adapter is not None:
                adapter.close()
            elif native is not None:
                try:
                    native.disconnect()
                finally:
                    if native.motion is not None:
                        native.motion.close()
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
