"""One RViz showcase entry point for the available gripper models."""

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from onrobot_gripper_demos.rviz_layout import showcase_rviz_config


_PARALLEL_MODELS = {'2fg7', '2fg14', 'rg2', 'rg6', 'rg2ft'}
_THREE_FINGER_MODELS = {'3fg15', '3fg25'}
_REFERENCE_FINGERTIP_POSITIONS = {'3fg15': '2', '3fg25': '3'}
_RVIZ_CONFIGS = {
    ('2fg7', 'conventional'): '2fg7_ros2_control_showcase.rviz',
    ('2fg7', 'realtime'): '2fg7_realtime_control_showcase.rviz',
    ('2fg14', 'conventional'): '2fg14_ros2_control_showcase.rviz',
    ('2fg14', 'realtime'): '2fg14_realtime_control_showcase.rviz',
    ('rg2', 'conventional'): 'rg2_ros2_control_showcase.rviz',
    ('rg2', 'realtime'): 'rg_realtime_control_panel.rviz',
    ('rg6', 'conventional'): 'rg6_ros2_control_showcase.rviz',
    ('rg6', 'realtime'): 'rg_realtime_control_panel.rviz',
    ('rg2ft', 'conventional'): 'rg2ft_conventional.rviz',
    ('rg2ft', 'realtime'): 'rg2ft_realtime.rviz',
}
_RVIZ_PARAMETERS = {
    '2fg7': {
        'minimum_effort_n': 20.0,
        'maximum_effort_n': 140.0,
        'default_effort_n': 20.0,
    },
    '2fg14': {
        'minimum_effort_n': 40.0,
        'maximum_effort_n': 280.0,
        'default_effort_n': 40.0,
    },
    'rg2': {
        'maximum_effort_n': 40.0,
        'default_effort_n': 10.0,
        'realtime_coordinate_profile': 'rg',
        'realtime_maximum_angular_velocity_rad_s': 1.175,
        'realtime_maximum_position_force_n': 40.0,
        'realtime_default_position_force_n': 10.0,
    },
    'rg2ft': {
        'maximum_effort_n': 40.0,
        'minimum_effort_n': 0.1,
        'default_effort_n': 10.0,
        'task_position_label': 'Native width',
        'realtime_coordinate_profile': 'rg',
        'realtime_maximum_angular_velocity_rad_s': 1.175,
        'realtime_maximum_position_force_n': 40.0,
        'realtime_default_position_force_n': 10.0,
    },
    'rg6': {
        'maximum_effort_n': 120.0,
        'default_effort_n': 20.0,
        'realtime_coordinate_profile': 'rg',
        'realtime_maximum_angular_velocity_rad_s': 0.849,
        'realtime_maximum_position_force_n': 120.0,
        'realtime_default_position_force_n': 20.0,
    },
}


def _include_selected_model(context):
    model = LaunchConfiguration('model').perform(context)
    control = LaunchConfiguration('control').perform(context)
    backend = LaunchConfiguration('backend').perform(context)
    if (LaunchConfiguration('robot_side_qc', default='true').perform(context) == 'false'
            and model not in _PARALLEL_MODELS):
        raise RuntimeError('Robot-side Quick Changer removal is available for 2fg7, 2fg14, rg2, rg6 and rg2ft')
    selection = LaunchConfiguration('isaac_controller', default='joint_drive').perform(context)
    if selection == 'conventional' and (backend != 'isaac' or model not in ('2fg7', '2fg14', 'rg2', 'rg6', 'rg2ft')):
        raise RuntimeError('isaac_controller:=conventional requires backend:=isaac and a supported parallel model')
    direction = LaunchConfiguration('grip_direction').perform(context)
    if direction == 'internal' and (model not in ('2fg7', '2fg14', '3fg15', '3fg25') or control != 'conventional'):
        raise RuntimeError('Internal grip requires conventional 2FG or 3FG control')
    visualize_imu = LaunchConfiguration('visualize_imu', default='false').perform(context) == 'true'
    zero_on_start = LaunchConfiguration('zero_force_torque_on_start', default='false').perform(context) == 'true'
    if zero_on_start and (model != 'rg2ft' or backend not in ('real', 'isaac')):
        raise RuntimeError('zero_force_torque_on_start:=true requires model:=rg2ft backend:=real or isaac')
    if visualize_imu and (model != 'rg2ft' or backend not in ('real', 'isaac')):
        raise RuntimeError('visualize_imu:=true requires model:=rg2ft backend:=real or isaac')
    port = LaunchConfiguration('port')

    if model in ('vg10', 'vgc10'):
        if control != 'conventional' or backend != 'real':
            raise RuntimeError('Vacuum control requires backend:=real control:=conventional; '
                               f'use onrobot_gripper_demos {model}_display.launch.py for geometry only')
        source = PythonLaunchDescriptionSource([
            get_package_share_directory('onrobot_gripper_demos'), '/launch/vacuum.launch.py'])
        arguments = {key: LaunchConfiguration(key) for key in (
            'model', 'host', 'port', 'transport', 'serial_device', 'baud_rate', 'slave_id',
            'start_rviz', 'namespace')}
        arguments['prefix'] = LaunchConfiguration('frame_prefix')
        arguments['layout'] = LaunchConfiguration('vacuum_layout')
        arguments['configuration'] = LaunchConfiguration('tool_configuration')
        return [IncludeLaunchDescription(source, launch_arguments=arguments.items())]

    if model in _PARALLEL_MODELS:
        use_sim_time = backend == 'isaac' or IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context)
        model_package = f'onrobot_{model}'
        rviz_config = '/'.join([
            get_package_share_directory(model_package),
            'rviz',
            _RVIZ_CONFIGS[(model, control)],
        ])
        source = PythonLaunchDescriptionSource([
            get_package_share_directory('onrobot_gripper_bringup'),
            '/launch/gripper.launch.py',
        ])
        arguments = {
            'grip_direction': direction,
            'configuration_mismatch_policy': LaunchConfiguration('configuration_mismatch_policy'),
            'tool_configuration': LaunchConfiguration('tool_configuration'),
            'mounting': LaunchConfiguration('mounting'),
            'fingertip': LaunchConfiguration('fingertip'),
            'extension': LaunchConfiguration('extension'),
            'model': model,
            'isaac_controller': LaunchConfiguration('isaac_controller', default='joint_drive'),
        'backend': LaunchConfiguration('backend'),
            'transport': LaunchConfiguration('transport'),
            'host': LaunchConfiguration('host'),
            'port': port,
            'serial_device': LaunchConfiguration('serial_device'),
            'baud_rate': LaunchConfiguration('baud_rate'),
            'rtu_parity': LaunchConfiguration('rtu_parity'),
            'slave_id': LaunchConfiguration('slave_id'),
            'connect_timeout_ms': LaunchConfiguration('connect_timeout_ms'),
            'read_timeout_ms': LaunchConfiguration('read_timeout_ms'),
            'write_timeout_ms': LaunchConfiguration('write_timeout_ms'),
            'namespace': LaunchConfiguration('namespace'),
            'frame_prefix': LaunchConfiguration('frame_prefix'),
            'fake_motion_mode': LaunchConfiguration('fake_motion_mode'),
            'fake_motion_speed_m_s': LaunchConfiguration(
                'fake_motion_speed_m_s'),
            'fake_stall': LaunchConfiguration('fake_stall'),
            'isaac_joint_commands_topic': LaunchConfiguration(
                'isaac_joint_commands_topic'),
            'isaac_joint_states_topic': LaunchConfiguration(
                'isaac_joint_states_topic'),
            'isaac_state_timeout_ms': LaunchConfiguration(
                'isaac_state_timeout_ms'),
            'use_sim_time': str(use_sim_time).lower(),
            'realtime_update_rate_hz': LaunchConfiguration(
                'realtime_update_rate_hz'),
            'controller_manager_update_rate_hz': LaunchConfiguration(
                'controller_manager_update_rate_hz'),
            'state_publish_rate_hz': LaunchConfiguration(
                'state_publish_rate_hz'),
            'supply_power_w': LaunchConfiguration('supply_power_w'),
            'conventional_speed_percent': LaunchConfiguration(
                'conventional_speed_percent'),
            'visual_detail': LaunchConfiguration('visual_detail'),
            'robot_side_qc': LaunchConfiguration('robot_side_qc'),
            'gripper_stall_timeout_s': LaunchConfiguration(
                'gripper_stall_timeout_s'),
            'start_realtime_controller': (
                'true' if control == 'realtime' else 'false'),
        }
        if model == 'rg2ft':
            arguments['motion_feedback_timeout_ms'] = LaunchConfiguration('motion_feedback_timeout_ms', default='500')
            arguments['enable_sensor_settings'] = LaunchConfiguration('enable_sensor_settings', default='false')
            arguments['zero_force_torque_on_start'] = LaunchConfiguration('zero_force_torque_on_start', default='false')
        pose_nodes = []
        if model == 'rg2ft':
            pose_nodes.append(Node(
                package='onrobot_gripper_demos', executable='rg2ft_wrench_markers',
                namespace=LaunchConfiguration('namespace'), output='screen',
                parameters=[{'use_sim_time': use_sim_time}]))
        if visualize_imu:
            # Exactly one publisher owns world -> base_link in this showcase.
            arguments['publish_base_frame'] = 'false'
            pose_nodes.append(Node(
                package='onrobot_gripper_demos', executable='imu_gripper_pose',
                namespace=LaunchConfiguration('namespace'), output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'base_frame': LaunchConfiguration('frame_prefix').perform(context) + 'base_link',
                    'ignore_yaw': LaunchConfiguration('imu_ignore_yaw', default='true').perform(context) == 'true',
                    'timeout_s': int(LaunchConfiguration('motion_feedback_timeout_ms', default='500').perform(context))/1000.0,
                }]))
        rviz_parameters = dict(_RVIZ_PARAMETERS.get(model, {}))
        if model == 'rg2ft':
            rviz_parameters['rg2ft_enable_sensor_settings'] = backend in ('real', 'isaac') and (
                zero_on_start or LaunchConfiguration('enable_sensor_settings', default='false').perform(context) == 'true')
        if selection == 'conventional' and model in ('rg2', 'rg6'):
            rviz_parameters['default_effort_n'] = 10.0
        if direction == 'internal':
            rviz_parameters.update(conventional_grip_direction='internal',
                                   action_name='internal_gripper_controller/gripper_cmd')
        rviz_parameters['use_sim_time'] = use_sim_time
        start_rviz = IfCondition(LaunchConfiguration('start_rviz'))
        rviz_config, cleanup = showcase_rviz_config(
            rviz_config, LaunchConfiguration('frame_prefix').perform(context),
            start_rviz.evaluate(context))
        return [
            *pose_nodes,
            IncludeLaunchDescription(
                source, launch_arguments=arguments.items()),
            *cleanup,
            Node(
                package='rviz2', executable='rviz2', name='rviz2',
                namespace=LaunchConfiguration('namespace'), output='screen',
                arguments=['-d', rviz_config],
                parameters=[rviz_parameters],
                condition=start_rviz),
        ]

    if any(LaunchConfiguration(key).perform(context)
           for key in ('tool_configuration', 'mounting', 'extension')):
        raise RuntimeError(
            '3FG stock assemblies use fingertip and fingertip_position; '
            'custom assembly files, inward/outward mounting and extensions are not supported')
    if control == 'realtime':
        raise RuntimeError(
            f"model '{model}' does not implement realtime control; "
            'use control:=conventional')
    if backend == 'fake' and (
            float(LaunchConfiguration('fake_motion_speed_m_s').perform(context)) != 0.0 or
            LaunchConfiguration('fake_stall').perform(context) != '0'):
        raise RuntimeError('Three-finger fake motion does not support fake_motion_speed_m_s or fake_stall')

    configured_fingertip_position = LaunchConfiguration(
        'fingertip_position').perform(context)
    fingertip_position = (
        _REFERENCE_FINGERTIP_POSITIONS[model]
        if configured_fingertip_position == 'auto'
        else configured_fingertip_position)
    source = PythonLaunchDescriptionSource([
        get_package_share_directory('onrobot_gripper_demos'),
        '/launch/three_finger_showcase.launch.py',
    ])
    arguments = {
        'model': model,
        'backend': backend,
        'grip_direction': direction,
        'isaac_state_timeout_ms': LaunchConfiguration('isaac_state_timeout_ms'),
        'fake_motion_mode': LaunchConfiguration('fake_motion_mode'),
        'host': LaunchConfiguration('host'),
        'port': port,
        'transport': LaunchConfiguration('transport'),
        'serial_device': LaunchConfiguration('serial_device'),
        'baud_rate': LaunchConfiguration('baud_rate'),
        'rtu_parity': LaunchConfiguration('rtu_parity'),
        'slave_id': LaunchConfiguration('slave_id'),
        'connect_timeout_ms': LaunchConfiguration('connect_timeout_ms'),
        'read_timeout_ms': LaunchConfiguration('read_timeout_ms'),
        'write_timeout_ms': LaunchConfiguration('write_timeout_ms'),
        'fingertip_position': fingertip_position,
        'fingertip_material': LaunchConfiguration('fingertip'),
        'configuration_mismatch_policy': LaunchConfiguration('configuration_mismatch_policy'),
        'start_rviz': LaunchConfiguration('start_rviz'),
        'namespace': LaunchConfiguration('namespace'),
        'frame_prefix': LaunchConfiguration('frame_prefix'),
    }
    return [IncludeLaunchDescription(
        source, launch_arguments=arguments.items())]


def generate_launch_description():
    """Declare the public showcase interface."""
    return LaunchDescription([
        DeclareLaunchArgument('robot_side_qc', default_value='true', choices=['true', 'false'],
                             description='Include the removable robot-side Quick Changer'),
        DeclareLaunchArgument('vacuum_layout', default_value='auto', description='VG10/VGC10 cup layout; see the model guide'),
        DeclareLaunchArgument('visualize_imu', default_value='false', choices=['true', 'false'],
                              description='RG2-FT: show measured roll and pitch relative to gravity'),
        DeclareLaunchArgument('imu_ignore_yaw', default_value='true', choices=['true'],
                              description='Show IMU tilt without heading changes'),
        DeclareLaunchArgument('zero_force_torque_on_start', default_value='false', choices=['true', 'false'],
                              description='RG2-FT only: zero unloaded, stationary F/T sensors once at startup'),
        DeclareLaunchArgument('enable_sensor_settings', default_value='false', choices=['true', 'false'],
            description='Allow explicit RG2-FT zero/unzero services; never zeros automatically'),
        DeclareLaunchArgument('motion_feedback_timeout_ms', default_value='500',
                              description='RG2-FT host motion feedback timeout, 100-1000 ms'),
        DeclareLaunchArgument('grip_direction', default_value='external',
                              choices=['external', 'internal'],
                              description='Conventional 2FG/3FG grip direction; 2FG internal grip requires an explicit assembly'),
        DeclareLaunchArgument('configuration_mismatch_policy', default_value='update',
                              choices=['update', 'reject'],
                              description='Check selected real finger settings: update differences or reject a mismatch'),
        DeclareLaunchArgument('tool_configuration', default_value='',
                              description='Customer assembly YAML; real 2FG requires explicit device settings'),
        DeclareLaunchArgument('mounting', default_value='',
                              description='Standard inward/outward mounting; match the physical assembly for real control'),
        DeclareLaunchArgument('fingertip', default_value='',
                              description='Standard fingertip assembly; see supported configurations in the description guide'),
        DeclareLaunchArgument('extension', default_value='',
                              description='RG finger extension: none, 50mm or 100mm (fake/Isaac)'),
        DeclareLaunchArgument(
            'model', default_value='2fg7',
            choices=['2fg7', '2fg14', 'rg2', 'rg6', 'rg2ft', '3fg15', '3fg25', 'vg10', 'vgc10']),
        DeclareLaunchArgument(
            'control', default_value='conventional',
            choices=['conventional', 'realtime']),
        DeclareLaunchArgument('isaac_controller', default_value='joint_drive',
                              choices=['joint_drive', 'conventional'],
                              description='Isaac control path; conventional supports standard 2FG7, 2FG14, RG2 and RG6'),
        DeclareLaunchArgument(
            'backend', default_value='real', choices=['real', 'fake', 'isaac']),
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument(
            'port', default_value='502',
            description=(
                'Modbus TCP port reported by the gripper configuration')),
        DeclareLaunchArgument(
            'transport', default_value='tcp', choices=['tcp', 'rtu'],
            description='Modbus transport used by real hardware'),
        DeclareLaunchArgument(
            'serial_device', default_value='/dev/ttyUSB0',
            description='Serial device used when transport:=rtu'),
        DeclareLaunchArgument(
            'baud_rate', default_value='1000000',
            choices=['115200', '1000000'],
            description='RTU baud rate used when transport:=rtu'),
        DeclareLaunchArgument(
            'rtu_parity', default_value='even', choices=['even'],
            description='RTU parity; OnRobot framing is 8E1'),
        DeclareLaunchArgument(
            'slave_id', default_value='65', choices=['65', '66', '67'],
            description='Modbus device address for the mounting position'),
        DeclareLaunchArgument(
            'connect_timeout_ms', default_value='1000',
            description='Modbus connection timeout in milliseconds'),
        DeclareLaunchArgument(
            'read_timeout_ms', default_value='1000',
            description='Modbus read response timeout in milliseconds'),
        DeclareLaunchArgument(
            'write_timeout_ms', default_value='1000',
            description='Modbus write response timeout in milliseconds'),
        DeclareLaunchArgument(
            'fake_motion_mode', default_value='auto',
            choices=['auto', 'unloaded', 'instant'],
            description='Fake motion: auto uses unloaded motion unless a fixed speed is set'),
        DeclareLaunchArgument(
            'fake_motion_speed_m_s', default_value='0.0',
            description='Fake-only deterministic conventional motion rate'),
        DeclareLaunchArgument(
            'fake_stall', default_value='0', choices=['0', '1'],
            description='Fake-only conventional stall injection'),
        DeclareLaunchArgument(
            'isaac_joint_commands_topic', default_value='isaac_joint_commands',
            description='Isaac physical-joint command topic'),
        DeclareLaunchArgument(
            'isaac_joint_states_topic', default_value='isaac_joint_states',
            description='Isaac physical-joint feedback topic'),
        DeclareLaunchArgument(
            'isaac_state_timeout_ms', default_value='250',
            description='Maximum age of Isaac joint feedback'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock for non-Isaac backends'),
        DeclareLaunchArgument(
            'realtime_update_rate_hz', default_value='auto',
            description='Realtime hardware exchange rate'),
        DeclareLaunchArgument(
            'controller_manager_update_rate_hz', default_value='100',
            description='ros2_control controller-manager update rate in hertz'),
        DeclareLaunchArgument(
            'state_publish_rate_hz', default_value='100',
            description=(
                'Typed and realtime state publication rate in hertz')),
        DeclareLaunchArgument(
            'gripper_stall_timeout_s', default_value='2.0',
            description='Time below the stall threshold before an action stalls'),
        DeclareLaunchArgument(
            'supply_power_w', default_value='48',
            description='2FG supply-power budget reapplied after connection'),
        DeclareLaunchArgument(
            'conventional_speed_percent', default_value='50',
            description=(
                '2FG conventional motion speed as a device percentage; '
                'valid values are 1..100 and ignored by RG')),
        DeclareLaunchArgument(
            'visual_detail', default_value='detailed',
            choices=['detailed', 'low'],
            description=(
                '2FG7 body visual detail; low preserves all collision meshes '
                'and kinematic geometry')),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('frame_prefix', default_value=''),
        DeclareLaunchArgument(
            'fingertip_position', default_value='auto',
            choices=['auto', '1', '2', '3'],
            description=(
                'Physical 3FG fingertip position; auto selects the model '
                'reference configuration')),
        OpaqueFunction(function=_include_selected_model),
    ])
