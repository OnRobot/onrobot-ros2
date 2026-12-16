"""Display the fixed HEX assembly and its mounting frames."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
from onrobot_gripper_description.vacuum_common import validate_frame_names


def display(context):
    share = get_package_share_path('onrobot_hex')
    options = {key: LaunchConfiguration(key).perform(context)
               for key in ('variant', 'quick_changer', 'qc_mass_kg', 'prefix')}
    namespace = LaunchConfiguration('namespace').perform(context)
    validate_frame_names(options['prefix'], namespace)
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    model = xacro.process_file(str(share / 'urdf/onrobot_hex.urdf.xacro'), mappings=options)
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace, remappings=remappings,
             parameters=[{'robot_description': ParameterValue(model.toxml(), value_type=str)}]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('start_rviz')),
             namespace=namespace, remappings=remappings,
             arguments=['-d', LaunchConfiguration('rviz_config'), '-f', options['prefix'] + 'hex_flange']),
    ]


def generate_launch_description():
    share = get_package_share_path('onrobot_hex')
    return LaunchDescription([
        DeclareLaunchArgument('variant', default_value='E', choices=['E', 'H']),
        DeclareLaunchArgument(
            'quick_changer', default_value='none', choices=['none', 'receiver', 'complete'],
            description='none or receiver: built-in socket; complete: add the mating tool plate'),
        DeclareLaunchArgument('qc_mass_kg', default_value='0', description='Mass to add for the optional tool plate, in kg'),
        DeclareLaunchArgument('prefix', default_value=''),
        DeclareLaunchArgument('namespace', default_value='', description='Namespace for model and TF topics'),
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=str(share / 'rviz/display.rviz')),
        OpaqueFunction(function=display),
    ])
