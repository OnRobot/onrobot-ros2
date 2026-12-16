# SPDX-License-Identifier: BSD-3-Clause
"""Start one RG2-FT collector, read-only unless sensor settings are enabled."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    timings = {
        'port': '502', 'poll_period_ms': '10', 'publish_period_ms': '10',
        'freshness_timeout_ms': '100', 'response_stale_timeout_ms': '100',
        'connect_timeout_ms': '1000', 'read_timeout_ms': '100',
    }
    arguments = [DeclareLaunchArgument('host', description='Numeric IPv4 device host'),
                 DeclareLaunchArgument('namespace', default_value=''),
                 DeclareLaunchArgument('enable_sensor_settings', default_value='false',
                                       description='Allow explicit force/torque zero and unzero requests'),
                 DeclareLaunchArgument('prefix', default_value='',
                                       description='Frame prefix, matching the gripper description')]
    arguments += [DeclareLaunchArgument(key, default_value=value)
                  for key, value in timings.items()]
    parameters = {key: ParameterValue(LaunchConfiguration(key), value_type=int)
                  for key in timings}
    parameters['host'] = ParameterValue(LaunchConfiguration('host'), value_type=str)
    parameters['prefix'] = ParameterValue(LaunchConfiguration('prefix'), value_type=str)
    parameters['enable_sensor_settings'] = ParameterValue(
        LaunchConfiguration('enable_sensor_settings'), value_type=bool)
    return LaunchDescription(arguments + [Node(
        package='onrobot_rg2ft_sensor', executable='rg2ft_sensor_node',
        name='rg2ft_sensor', namespace=LaunchConfiguration('namespace'),
        parameters=[parameters], output='screen',
        sigterm_timeout='5', sigkill_timeout='5',
    )])
