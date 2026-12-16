"""Launch standalone HEX acquisition without a gripper controller or GUI."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        'host': ('', str), 'port': ('502', int), 'variant': ('unspecified', str),
        'frame_id': ('hex_sensor', str), 'connect_timeout_ms': ('1000', int),
        'read_timeout_ms': ('100', int), 'poll_period_ms': ('10', int),
        'publish_period_ms': ('10', int), 'freshness_timeout_ms': ('100', int),
        'enable_sensor_settings': ('false', bool),
        'require_bias_confirmation': ('false', bool),
    }
    declarations = [DeclareLaunchArgument('namespace', default_value='')]
    declarations += [DeclareLaunchArgument(name, default_value=value)
                     for name, (value, _) in defaults.items()]
    parameters = {name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                  for name, (_, kind) in defaults.items()}
    return LaunchDescription(declarations + [Node(
        package='onrobot_hex_sensor', executable='hex_sensor_node',
        namespace=LaunchConfiguration('namespace'), output='screen',
        parameters=[parameters])])
