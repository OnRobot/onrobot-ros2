"""Control one RG2-FT through its Compute Box using Modbus TCP."""
from pathlib import Path
import tempfile
import yaml
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    if value('backend') not in ('real', 'fake', 'isaac'):
        raise RuntimeError('RG2-FT control requires backend:=real, fake or isaac')
    simulated = value('backend') == 'isaac'
    sim_time = simulated or value('use_sim_time') == 'true'
    if value('backend') == 'real' and (value('transport') != 'tcp' or value('slave_id') != '65'):
        raise RuntimeError('RG2-FT hardware requires TCP and slave_id:=65')
    zero_on_start = value('zero_force_torque_on_start') == 'true'
    if value('backend') == 'fake' and (value('enable_sensor_settings') == 'true' or zero_on_start):
        raise RuntimeError('Sensor settings are unavailable with fake hardware')
    rate = int(value('realtime_update_rate_hz'))
    publish_rate = float(value('state_publish_rate_hz'))
    manager_rate = int(value('controller_manager_update_rate_hz'))
    if not 20 <= rate <= 100 or not 0 < publish_rate <= 100 or not 1 <= manager_rate <= 1000:
        raise RuntimeError('RG2-FT exchange rate must be 20-100 Hz; publication rate above 0 and at most 100 Hz; manager rate 1-1000 Hz')
    if not 100 <= int(value('motion_feedback_timeout_ms')) <= 1000:
        raise RuntimeError('motion_feedback_timeout_ms must be 100-1000')
    share = Path(get_package_share_directory('onrobot_rg2ft'))
    mappings = {name: value(name) for name in (
        'robot_side_qc',
        'host', 'port', 'realtime_update_rate_hz', 'connect_timeout_ms',
        'read_timeout_ms', 'write_timeout_ms', 'motion_feedback_timeout_ms', 'frame_prefix', 'enable_sensor_settings', 'backend', 'fake_motion_mode', 'isaac_state_timeout_ms')}
    if zero_on_start:
        mappings['enable_sensor_settings'] = 'true'
    description = xacro.process_file(str(share / 'urdf/onrobot_rg2ft.control.xacro'),
                                     mappings=mappings).toxml()
    # Controller parameter files take precedence over node-option arguments on
    # some ros2_control releases. Resolve the values in one generated file.
    controller_config = yaml.safe_load((share / 'config/controllers.yaml').read_text())
    controller_config['/**/gripper_state_broadcaster']['ros__parameters'].update(
        publish_rate=publish_rate,
        mapping_source='device_measured' if value('backend') == 'real' else 'declarative')
    if simulated:
        controller_config['/**/recovery_controller']['ros__parameters']['safety_status_supported'] = False
    for key in controller_config:
        controller_config[key]['ros__parameters']['use_sim_time'] = sim_time
    controller_config['/**/realtime_controller']['ros__parameters'].update(
        state_publish_rate_hz=publish_rate, rg2ft_hardware_stop_feedback=value('backend') == 'real')
    controller_config['/**/gripper_controller']['ros__parameters']['stall_timeout'] = float(value('gripper_stall_timeout_s'))
    temporary = tempfile.TemporaryDirectory(prefix='onrobot-rg2ft-')
    controllers_path = Path(temporary.name) / 'controllers.yaml'
    controllers_path.write_text(yaml.safe_dump(controller_config))
    realtime = value('start_realtime_controller') == 'true'
    # Absolute namespaces work both directly and inside bringup's namespace
    # group. Event-triggered spawners run after that group's scope has ended.
    namespace = '/' + value('namespace').strip('/')
    manager = value('controller_manager') or '/' + '/'.join(
        part for part in (value('namespace').strip('/'), 'controller_manager') if part)
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace,
             parameters=[{'robot_description': description, 'frame_prefix': value('frame_prefix'), 'use_sim_time': sim_time}],
             output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             namespace=namespace,
             parameters=[{'robot_description': description}, str(controllers_path),
                         {'update_rate': manager_rate}], output='screen'),
        Node(package='onrobot_gripper_hardware', executable='joint_state_effort_filter',
             namespace=namespace,
             parameters=[{'use_sim_time': sim_time}], output='screen'),
    ]
    nodes.append(RegisterEventHandler(OnProcessExit(
        target_action=nodes[1], on_exit=[EmitEvent(event=Shutdown(
            reason='RG2-FT controller manager exited; see its error above'))])))
    # The simulation bridge publishes the measured base pose, including lifts.
    if value('publish_base_frame') == 'true' and not simulated:
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          namespace=namespace,
                          arguments=['--frame-id', value('base_parent_frame'),
                                     '--child-frame-id', value('frame_prefix') + 'base_link'],
                          output='screen'))
    previous = None
    for name in ('joint_state_broadcaster', 'parallel_gripper_limit_broadcaster',
                 'gripper_state_broadcaster', 'recovery_controller',
                 'gripper_controller', 'realtime_controller'):
        if name == 'gripper_controller' and zero_on_start:
            # Configure bias before either motion controller can accept commands.
            # Event actions run after the include's namespace scope has ended.
            zero = Node(package='onrobot_gripper_hardware', executable='zero_rg2ft_force_torque',
                        namespace=namespace, output='screen')
            def start_zero(event, _context, zero_node=zero):
                return [zero_node] if event.returncode == 0 else [EmitEvent(event=Shutdown(
                    reason='RG2-FT controller activation failed before startup zero'))]
            nodes.append(RegisterEventHandler(OnProcessExit(target_action=previous, on_exit=start_zero)))
            previous = zero
        args = [name, '--controller-manager', manager]
        if (name == 'gripper_controller' and realtime) or (name == 'realtime_controller' and not realtime):
            args.append('--inactive')
        current = Node(package='controller_manager', executable='spawner', namespace=namespace,
                       arguments=args, output='screen')
        if previous is None:
            nodes.append(current)
        else:
            def next_on_success(event, _context, next_node=current,
                                after_zero=(name == 'gripper_controller' and zero_on_start)):
                if event.returncode == 0:
                    return [next_node]
                return [EmitEvent(event=Shutdown(reason=(
                    'Startup F/T zero was not confirmed; see its error above' if after_zero else
                    'RG2-FT controller activation failed')))]
            nodes.append(RegisterEventHandler(OnProcessExit(target_action=previous, on_exit=next_on_success)))
        previous = current
    nodes.append(RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=lambda _: temporary.cleanup())])))
    return nodes


def generate_launch_description():
    arguments = {
        'zero_force_torque_on_start': 'false',
        'use_sim_time': 'false', 'isaac_state_timeout_ms': '250',
        'fake_motion_mode': 'auto', 'enable_sensor_settings': 'false', 'host': '127.0.0.1', 'port': '502', 'backend': 'real', 'transport': 'tcp',
        'slave_id': '65', 'connect_timeout_ms': '1000', 'read_timeout_ms': '1000',
        'write_timeout_ms': '1000', 'motion_feedback_timeout_ms': '500', 'realtime_update_rate_hz': '50',
        'controller_manager_update_rate_hz': '100', 'state_publish_rate_hz': '100',
        'start_realtime_controller': 'false', 'gripper_stall_timeout_s': '2.0',
        'namespace': '', 'controller_manager': '', 'frame_prefix': '',
        'publish_base_frame': 'true', 'base_parent_frame': 'world',
    }
    return LaunchDescription([
        DeclareLaunchArgument('robot_side_qc', default_value='true', choices=['true', 'false']),
        *[DeclareLaunchArgument(name, default_value=default) for name, default in arguments.items()],
        OpaqueFunction(function=_start),
    ])
