"""Inspect manually configured VG10 arms without a device connection."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from onrobot_gripper_description.vg10_configuration import ARMS, description, resolve, validate_names


def _nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    prefix, namespace = value('prefix'), value('namespace')
    validate_names(prefix, namespace)
    start_rviz = value('start_rviz')
    if start_rviz not in ('true', 'false'):
        raise ValueError('start_rviz must be true or false')
    angles = {a: float(value(a+'_deg')) for a in ARMS if value(a+'_deg') != 'auto'}
    resolved = resolve(value('layout'), configuration=value('configuration') or None,
                       arm_angles_deg=angles, cup_size_mm=value('cup_size_mm'))
    xml = description(resolved, prefix=prefix)
    params = {'robot_description': ParameterValue(xml, value_type=str)}
    zeros = {'zeros.'+prefix+j['name']: j['initial_position_rad'] for j in resolved['joints']}
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    nodes = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                  namespace=namespace, parameters=[params], remappings=remappings, output='screen'),
             Node(package='joint_state_publisher', executable='joint_state_publisher',
                  namespace=namespace, parameters=[params, zeros], output='screen')]
    if start_rviz == 'true':
        share = Path(get_package_share_directory('onrobot_vg10'))
        nodes.append(Node(package='rviz2', executable='rviz2', namespace=namespace,
                          arguments=['-d', str(share/'rviz/display.rviz'), '-f', prefix+'vg10_mount'],
                          remappings=remappings, output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('layout', default_value='sixteen_30',
                              description='sixteen_30, sixteen_15, eight_40, four_30_body or custom'),
        DeclareLaunchArgument('configuration', default_value='', description='Custom YAML; requires layout:=custom'),
        DeclareLaunchArgument('cup_size_mm', default_value='auto', choices=['auto', '15', '30', '40'],
                              description='Optional check of the selected stock cup size'),
        *[DeclareLaunchArgument(a+'_deg', default_value='auto',
                                description='Manual arm angle in degrees, 0 through 270; auto uses the layout') for a in ARMS],
        DeclareLaunchArgument('namespace', default_value='', description='Namespace for topics, including TF'),
        DeclareLaunchArgument('prefix', default_value='', description='Prefix for every link and joint'),
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=_nodes),
    ])
