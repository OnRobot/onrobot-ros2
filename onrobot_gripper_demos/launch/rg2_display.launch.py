"""View the configured RG2 geometry without connecting to hardware."""

import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from onrobot_gripper_description.configuration import description_rg, resolve_for_launch


def _nodes(context):
    share = Path(get_package_share_directory('onrobot_rg2'))
    prefix = LaunchConfiguration('prefix').perform(context)
    if prefix and not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', prefix):
        raise ValueError('prefix must contain only letters, digits and underscores')
    selections = {name: LaunchConfiguration(name).perform(context)
                  for name in ('tool_configuration', 'mounting', 'fingertip', 'extension')}
    resolved = resolve_for_launch(
        context, model='rg2', configuration=selections['tool_configuration'],
        mounting=selections['mounting'], fingertip=selections['fingertip'],
        extension=selections['extension'])
    tree = ET.fromstring(description_rg(resolved, {
        'backend': 'fake',
        'robot_side_qc': LaunchConfiguration('robot_side_qc', default='true').perform(context),
    }, prefix=prefix))
    # Reuse the configured physical description, without loading any controller.
    tree.remove(tree.find('ros2_control'))
    limit = tree.find(f"joint[@name='{prefix}finger_joint']/limit")
    lower, upper = float(limit.get('lower')), float(limit.get('upper'))
    value = LaunchConfiguration('joint_position').perform(context)
    position = (lower + upper) / 2 if value == 'auto' else float(value)
    if not math.isfinite(position) or not lower <= position <= upper:
        raise ValueError(f'joint_position must be between {lower:.12g} and '
                         f'{upper:.12g} radians for this finger configuration')
    description = ET.tostring(tree, encoding='unicode')
    namespace = LaunchConfiguration('namespace').perform(context)
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace,
             parameters=[{'robot_description': description, 'use_sim_time': use_sim_time}],
             output='screen'),
        Node(package='joint_state_publisher_gui' if gui else 'joint_state_publisher',
             executable='joint_state_publisher_gui' if gui else 'joint_state_publisher',
             namespace=namespace,
             parameters=[{'robot_description': description, 'rate': 30,
                          'use_mimic_tags': True, 'use_sim_time': use_sim_time,
                          'zeros.' + prefix + 'finger_joint': position}],
             output='screen'),
    ]
    if LaunchConfiguration('start_rviz').perform(context) == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', namespace=namespace,
                          arguments=['-d', str(share / 'rviz/display.rviz'),
                                     '-f', prefix + 'base_link'],
                          parameters=[{'use_sim_time': use_sim_time}], output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='',
                              description='ROS namespace for this viewer'),
        DeclareLaunchArgument('prefix', default_value='',
                              description='Prefix for link and joint names'),
        DeclareLaunchArgument('tool_configuration', default_value='',
                              description='Path to a tool configuration file'),
        DeclareLaunchArgument('mounting', default_value='',
                              description='Finger mounting preset; empty uses the default'),
        DeclareLaunchArgument('fingertip', default_value='',
                              description='Fingertip preset; empty uses standard rubber'),
        DeclareLaunchArgument('extension', default_value='',
                              description='Finger extension preset; empty uses no extension'),
        DeclareLaunchArgument('robot_side_qc', default_value='true', choices=['true', 'false'],
                              description='Include the robot-side Quick Changer'),
        DeclareLaunchArgument('joint_position', default_value='auto',
                              description='Initial joint angle in radians; auto uses mid-travel'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Show the physical joint slider'),
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=_nodes),
    ])
