"""Inspect the revised RG2-FT geometry without connecting to hardware."""

import math
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _nodes(context):
    share = Path(get_package_share_directory('onrobot_rg2ft'))
    prefix = LaunchConfiguration('prefix').perform(context)
    if prefix and not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', prefix):
        raise ValueError('prefix must contain only letters, digits and underscores')
    position = float(LaunchConfiguration('joint_position').perform(context))
    if not math.isfinite(position) or not 0.0 <= position <= 1.1881:
        raise ValueError('joint_position must be between 0 and 1.1881 radians')
    namespace = LaunchConfiguration('namespace').perform(context)
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    description = xacro.process_file(
        str(share / 'urdf/onrobot_rg2ft.urdf.xacro'),
        mappings={'prefix': prefix, 'robot_side_qc': LaunchConfiguration('robot_side_qc').perform(context)}).toxml()
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace, parameters=[{'robot_description': description}],
             output='screen'),
        Node(package='joint_state_publisher_gui' if gui else 'joint_state_publisher',
             executable='joint_state_publisher_gui' if gui else 'joint_state_publisher',
             namespace=namespace,
             parameters=[{'robot_description': description, 'rate': 30,
                          'zeros.' + prefix + 'right_outer_proximal_finger_joint': position}],
             output='screen'),
    ]
    if LaunchConfiguration('start_rviz').perform(context) == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', namespace=namespace,
                          arguments=['-d', str(share / 'rviz/display.rviz'),
                                     '-f', prefix + 'base_link'], output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_side_qc', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('namespace', default_value='',
                              description='ROS namespace for this viewer'),
        DeclareLaunchArgument('prefix', default_value='',
                              description='Prefix for every link, joint and material name'),
        DeclareLaunchArgument('joint_position', default_value='0.59405',
                              description='Initial physical joint angle in radians: 0 open, 1.1881 closed'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Show the physical joint slider'),
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=_nodes),
    ])
