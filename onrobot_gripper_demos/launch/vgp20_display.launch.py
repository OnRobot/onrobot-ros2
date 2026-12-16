"""View the fixed VGP20 stock assembly without connecting to hardware."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
from onrobot_gripper_description.vacuum_common import validate_frame_names


def _nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    prefix, namespace = value('prefix'), value('namespace')
    validate_frame_names(prefix, namespace)
    for name in ('include_robot_qc', 'start_rviz'):
        if value(name) not in ('true', 'false'):
            raise ValueError(f'{name} must be true or false')
    share = Path(get_package_share_directory('onrobot_vgp20'))
    xml = xacro.process_file(str(share/'urdf/onrobot_vgp20.urdf.xacro'),
                             mappings={'prefix': prefix, 'include_robot_qc': value('include_robot_qc'),
                                       'mass_kg': value('mass_kg')}).toxml()
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    nodes = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                  namespace=namespace,
                  parameters=[{'robot_description': ParameterValue(xml, value_type=str)}],
                  remappings=remappings, output='screen')]
    if value('start_rviz') == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', namespace=namespace,
                          arguments=['-d', str(share/'rviz/display.rviz'), '-f', prefix+'vgp20_mount'],
                          remappings=remappings, output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('include_robot_qc', default_value='true', choices=['true', 'false'],
                              description='Include the removable robot-side Quick Changer'),
        DeclareLaunchArgument('prefix', default_value='', description='Prefix for all link and joint names'),
        DeclareLaunchArgument('mass_kg', default_value='2.55',
                              description='Total mass of the displayed assembly, in kg'),
        DeclareLaunchArgument('namespace', default_value='', description='Namespace for the model and TF topics'),
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=_nodes),
    ])
