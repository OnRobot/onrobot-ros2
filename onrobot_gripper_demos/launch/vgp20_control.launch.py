"""VGP20 control without a robot or physical-description dependency."""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


COMMANDS = ('channel', 'mode', 'vacuum_percent', 'command_sequence',
            'recover_sequence', 'command_deadline', 'require_grip')
STATES = ('vacuum_a_percent', 'vacuum_b_percent', 'vacuum_c_percent', 'vacuum_d_percent',
          'grip_a_status', 'grip_b_status', 'grip_c_status', 'grip_d_status',
          'release_a_status', 'release_b_status', 'release_c_status', 'release_d_status',
          'pump_current_a', 'electronics_current_a', 'voltage_24v_v', 'voltage_5v_v',
          'temperature_c', 'busy', 'supply_fault', 'quick_changer_fault', 'feedback_valid',
          'response_received_steady_s', 'connected', 'faulted', 'sample_sequence', 'applied_sequence',
          'rejected_sequence', 'recovery_sequence', 'recovery_success', 'error_code', 'command_owner')


def control_description(resource, parameters):
    """A stationary root hosts GPIO. It is not a physical VGP20 model."""
    robot = ET.Element('robot', name='vgp20_control')
    ET.SubElement(robot, 'link', name=resource+'_mount')
    control = ET.SubElement(robot, 'ros2_control', name=resource+'_system', type='system')
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'onrobot_gripper_hardware/OnRobotVgp20System'
    for key, value in parameters.items():
        ET.SubElement(hardware, 'param', name=key).text = str(value)
    gpio = ET.SubElement(control, 'gpio', name=resource)
    for name in COMMANDS:
        ET.SubElement(gpio, 'command_interface', name=name)
    for name in STATES:
        ET.SubElement(gpio, 'state_interface', name=name)
    return ET.tostring(robot, encoding='unicode')


def _nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    prefix, namespace = value('prefix'), value('namespace')
    if prefix and not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', prefix):
        raise ValueError('prefix must contain letters, digits or underscores and not start with a digit')
    if namespace and namespace != '/' and not re.fullmatch(r'/?[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*', namespace):
        raise ValueError('namespace must contain valid ROS name segments')
    resource = prefix+'vgp20'
    xml = control_description(resource, {name: value(name) for name in
        ('host', 'port', 'slave_id', 'timeout_ms', 'poll_period_ms', 'state_timeout_ms')})
    params = {'robot_description': ParameterValue(xml, value_type=str)}
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=namespace,
             parameters=[params], remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node', namespace=namespace,
             parameters=[params, {'update_rate': 100,
                 'vgp20_controller.type': 'onrobot_gripper_controllers/Vgp20Controller'}], output='screen'),
        Node(package='controller_manager', executable='spawner', namespace=namespace,
             arguments=['vgp20_controller', '--controller-manager', 'controller_manager',
                        '--controller-ros-args', '--ros-args -p resource:='+resource], output='screen'),
    ]
    if value('start_rviz') == 'true':
        share = Path(get_package_share_directory('onrobot_gripper_rviz_plugins'))
        nodes.append(Node(package='rviz2', executable='rviz2', namespace=namespace,
            arguments=['-d', str(share/'rviz/vgp20_control.rviz'), '-f', resource+'_mount'],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')], output='screen'))
    return nodes


def generate_launch_description():
    defaults = {'host': '192.168.1.1', 'port': '502', 'slave_id': '65',
                'timeout_ms': '250', 'poll_period_ms': '50', 'state_timeout_ms': '500',
                'prefix': '', 'namespace': ''}
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        DeclareLaunchArgument('backend', default_value='real', choices=['real'],
                              description='VGP20 control uses Compute Box TCP. Simulation is not provided.'),
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=_nodes)])
