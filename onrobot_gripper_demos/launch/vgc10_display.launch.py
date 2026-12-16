"""Inspect a fixed VGC10 evaluation layout in RViz without device control."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from onrobot_gripper_description.vacuum_configuration import description, resolve, validate_names


def _nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    prefix, namespace = value('prefix'), value('namespace')
    validate_names(prefix, namespace)
    start_rviz = value('start_rviz')
    if start_rviz not in ('true', 'false'):
        raise ValueError('start_rviz must be true or false')
    resolved = resolve(value('layout'), configuration=value('configuration') or None,
                       adapter_rotation_deg=value('adapter_rotation_deg'), cup_size_mm=value('cup_size_mm'))
    # Resolve and expand everything before returning any publisher action.
    xml = description(resolved, prefix=prefix)
    params = {'robot_description': ParameterValue(xml, value_type=str)}
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    nodes = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                  namespace=namespace, parameters=[params], remappings=remappings, output='screen'),
             Node(package='joint_state_publisher', executable='joint_state_publisher',
                  namespace=namespace, parameters=[params], output='screen')]
    if start_rviz == 'true':
        share = Path(get_package_share_directory('onrobot_vgc10'))
        nodes.append(Node(package='rviz2', executable='rviz2', namespace=namespace,
                          arguments=['-d', str(share/'rviz/display.rviz'), '-f', prefix+'vgc10_mount'],
                          remappings=remappings, output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('layout', default_value='three_40_adapter',
                              description='single_40_extension, three_40_adapter, four_30_body, seven_15_adapter or custom'),
        DeclareLaunchArgument('configuration', default_value='', description='Custom layout YAML; requires layout:=custom'),
        DeclareLaunchArgument('adapter_rotation_deg', default_value='auto', choices=['auto', '0', '90'],
                              description='0 separates channels; 90 joins them; auto uses the selected layout'),
        DeclareLaunchArgument('cup_size_mm', default_value='auto', choices=['auto', '15', '30', '40'],
                              description='Optional check of the selected stock cup size'),
        DeclareLaunchArgument('namespace', default_value='', description='Namespace for topics, including TF'),
        DeclareLaunchArgument('prefix', default_value='', description='Prefix for all link and joint names'),
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=_nodes),
    ])
