"""Shared native-diameter control showcase for 3FG15 and 3FG25."""

import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from onrobot_gripper_description.three_finger_configuration import resolve

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch.substitutions import PathJoinSubstitution

from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from onrobot_gripper_demos.rviz_layout import showcase_rviz_config


def _fingertip_position(context):
    position = LaunchConfiguration('fingertip_position').perform(context)
    if position == 'auto':
        model = LaunchConfiguration('model').perform(context)
        # Same reference mountings as the unified showcase. The hardware
        # still verifies this against the device before accepting commands.
        return {'3fg15': '2', '3fg25': '3'}[model]
    return position


def _controller_config():
    path = Path(get_package_share_directory('onrobot_gripper_demos')) / 'launch/three_finger_controllers.yaml'
    config = yaml.safe_load(path.read_text())
    manager_rate = float(config['/**/controller_manager']['ros__parameters']['update_rate'])
    state = config['/**/gripper_state_broadcaster']['ros__parameters']
    publish_rate = float(state['publish_rate'])
    # A zero per-controller rate inherits the manager rate in ros2_control.
    update_rate = float(state.get('update_rate', 0)) or manager_rate
    if (not all(math.isfinite(rate) and rate > 0 for rate in
                (manager_rate, publish_rate, update_rate)) or
            update_rate != manager_rate or publish_rate < manager_rate):
        raise ValueError('3FG generic state must update every controller cycle and '
                         'publish_rate must be at least the controller_manager update_rate')
    return str(path)


def _nodes(context):
    model = LaunchConfiguration('model').perform(context)
    backend = LaunchConfiguration('backend').perform(context)
    configuration = resolve(model, _fingertip_position(context),
                            LaunchConfiguration('fingertip_material').perform(context))
    package = f'onrobot_{model}'
    share = FindPackageShare(package)
    description = ParameterValue(Command([
        'xacro ',
        PathJoinSubstitution([
            share, 'urdf', f'realmesh_onrobot_{model}.urdf.xacro']),
        ' host:=', LaunchConfiguration('host'),
        ' port:=', LaunchConfiguration('port'),
        ' transport:=', LaunchConfiguration('transport'),
        ' serial_device:=', LaunchConfiguration('serial_device'),
        ' baud_rate:=', LaunchConfiguration('baud_rate'),
        ' rtu_parity:=', LaunchConfiguration('rtu_parity'),
        ' slave_id:=', LaunchConfiguration('slave_id'),
        ' connect_timeout_ms:=', LaunchConfiguration('connect_timeout_ms'),
        ' read_timeout_ms:=', LaunchConfiguration('read_timeout_ms'),
        ' write_timeout_ms:=', LaunchConfiguration('write_timeout_ms'),
        ' fingertip_position:=', str(configuration['fingertip_position']),
        ' fingertip_material:=', configuration['fingertip_material'],
        ' configuration_mismatch_policy:=', LaunchConfiguration('configuration_mismatch_policy'),
        ' backend:=', LaunchConfiguration('backend'),
        ' fake_motion_mode:=', LaunchConfiguration('fake_motion_mode'),
        ' isaac_state_timeout_ms:=', LaunchConfiguration('isaac_state_timeout_ms'),
        ' isaac_three_finger_commands_topic:=', LaunchConfiguration('isaac_three_finger_commands_topic'),
        ' isaac_three_finger_states_topic:=', LaunchConfiguration('isaac_three_finger_states_topic'),
    ]), value_type=str)
    controller_config = _controller_config()
    rviz_preset = Path(get_package_share_directory('onrobot_3fg25')) / 'rviz/3fg25_control_showcase.rviz'
    frame_prefix = LaunchConfiguration('frame_prefix').perform(context)
    start_rviz = IfCondition(LaunchConfiguration('start_rviz'))
    rviz_config, cleanup = showcase_rviz_config(str(rviz_preset), frame_prefix, start_rviz.evaluate(context))
    individual_spawners = IfCondition('false' if backend == 'isaac' else 'true')

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen', parameters=[{'robot_description': description,
                                         'frame_prefix': LaunchConfiguration('frame_prefix'),
                                         'use_sim_time': backend == 'isaac'}],
            remappings=[('/robot_description', 'robot_description')]),
        Node(
            package='controller_manager', executable='ros2_control_node',
            output='screen', parameters=[{'robot_description': description, 'use_sim_time': backend == 'isaac'},
                                         controller_config],
            remappings=[('/robot_description', 'robot_description')]),
        Node(
            package='controller_manager', executable='spawner',
            output='screen',
            condition=individual_spawners,
            arguments=['joint_state_broadcaster', '--controller-manager',
                       'controller_manager']),
        Node(
            package='controller_manager', executable='spawner',
            output='screen',
            condition=individual_spawners,
            arguments=[
                'gripper_state_broadcaster', '--controller-manager',
                'controller_manager', '--controller-ros-args',
                '--ros-args -p model:=' + model + ' -p mapping_source:=' +
                ('declarative' if backend != 'real' else 'device_measured')]),
        Node(
            package='controller_manager', executable='spawner',
            output='screen',
            condition=individual_spawners,
            arguments=['three_finger_limit_broadcaster',
                       '--controller-manager',
                       'controller_manager']),
        Node(
            package='controller_manager', executable='spawner',
            output='screen',
            condition=individual_spawners,
            arguments=['diameter_controller', '--controller-manager',
                       'controller_manager', '--controller-ros-args',
                       '--ros-args -p model:=' + model]),
        Node(
            package='onrobot_gripper_hardware',
            executable='joint_state_effort_filter', output='screen'),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            output='screen', arguments=[
                '--x', '0', '--y', '0', '--z', '0', '--frame-id', 'world',
                '--child-frame-id',
                [LaunchConfiguration('frame_prefix'), 'base_link']]),
        *cleanup,
        Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', rviz_config, '-f', frame_prefix + 'base_link'],
            parameters=[{'three_finger_grip_direction': LaunchConfiguration('grip_direction'),
                         'use_sim_time': backend == 'isaac'}],
            condition=start_rviz),
    ]
    if backend == 'isaac':
        # Finish loading before taking the simulator's command lease. Loading
        # another controller can otherwise interrupt the manager's first cycles.
        nodes.append(Node(package='controller_manager', executable='spawner',
                          output='screen', arguments=[
                              'joint_state_broadcaster', 'gripper_state_broadcaster',
                              'three_finger_limit_broadcaster', 'recovery_controller',
                              'diameter_controller', '--activate-as-group',
                              '--controller-manager', 'controller_manager',
                              '--controller-ros-args', '--ros-args -p model:=' + model +
                              ' -p mapping_source:=declarative']))
    return [GroupAction([
        PushRosNamespace(LaunchConfiguration('namespace')), *nodes])]


def generate_launch_description():
    """Declare the internal three-finger showcase composition."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'model', default_value='3fg25', choices=['3fg15', '3fg25']),
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='502'),
        DeclareLaunchArgument('transport', default_value='tcp', choices=['tcp', 'rtu']),
        DeclareLaunchArgument('serial_device', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud_rate', default_value='1000000', choices=['115200', '1000000']),
        DeclareLaunchArgument('rtu_parity', default_value='even', choices=['even']),
        DeclareLaunchArgument('slave_id', default_value='65', choices=['65', '66', '67']),
        DeclareLaunchArgument('connect_timeout_ms', default_value='1000'),
        DeclareLaunchArgument('read_timeout_ms', default_value='1000'),
        DeclareLaunchArgument('write_timeout_ms', default_value='1000'),
        DeclareLaunchArgument('backend', default_value='real', choices=['real', 'fake', 'isaac']),
        DeclareLaunchArgument('isaac_state_timeout_ms', default_value='250'),
        DeclareLaunchArgument('isaac_three_finger_commands_topic', default_value='isaac_three_finger_commands'),
        DeclareLaunchArgument('isaac_three_finger_states_topic', default_value='isaac_three_finger_states'),
        DeclareLaunchArgument('fake_motion_mode', default_value='auto',
                              choices=['auto', 'unloaded', 'instant']),
        DeclareLaunchArgument(
            'fingertip_position', default_value='auto',
            choices=['auto', '1', '2', '3'],
            description='Reference mounting: 2 for 3FG15, 3 for 3FG25. '
                        'Set 1, 2 or 3 to match a different physical mounting.'),
        DeclareLaunchArgument('fingertip_material', default_value='auto',
                              description='Stock tip selector; see the 3FG configuration guide'),
        DeclareLaunchArgument('configuration_mismatch_policy', default_value='update',
                              choices=['update', 'reject']),
        DeclareLaunchArgument('grip_direction', default_value='external', choices=['external', 'internal']),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('frame_prefix', default_value=''),
        OpaqueFunction(function=_nodes),
    ])
