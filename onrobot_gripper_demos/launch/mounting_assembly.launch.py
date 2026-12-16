"""Show a HEX, outward bracket or Dual Quick Changer with moving 2FG7s."""
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def setup(context):
    kind = LaunchConfiguration('mount').perform(context)
    share = get_package_share_path('onrobot_gripper_demos')
    description = xacro.process_file(str(share / 'urdf/mounting_assembly.urdf.xacro'),
                                     mappings={'mount': kind}).toxml()
    actions = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                    name='assembly_state_publisher',
                    parameters=[{'robot_description': ParameterValue(description, value_type=str)}])]
    launch_file = get_package_share_path('onrobot_gripper_bringup') / 'launch/gripper.launch.py'
    for side in (('left', 'right') if kind == 'dual' else ('left',)):
        # The combined model publishes the fixed joints once. Each stock gripper
        # publishes only its moving TF on the shared tree, using its own joint states.
        actions.append(GroupAction([
            SetRemap(src='/tf_static', dst=f'/{side}/local_tf_static'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_file)),
                                     launch_arguments={
                                         'model': '2fg7', 'backend': 'fake', 'namespace': side,
                                         'frame_prefix': side + '_', 'publish_base_frame': 'false',
                                         'robot_side_qc': 'false' if kind in ('dual', 'hex') else 'true',
                                     }.items()),
        ]))
    actions.append(Node(package='rviz2', executable='rviz2',
                        condition=IfCondition(LaunchConfiguration('start_rviz')),
                        arguments=['-d', str(share / 'rviz/mounting_assembly.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mount', default_value='dual', choices=['dual', 'bracket45', 'bracket90', 'hex']),
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
