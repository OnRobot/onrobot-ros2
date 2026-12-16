"""Conventional vacuum control using the selected tool's physical description."""
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


_COMMANDS = ('channel', 'mode', 'vacuum_percent', 'command_sequence', 'recover_sequence', 'command_deadline')
_STATES = ('vacuum_a_percent', 'vacuum_b_percent', 'current_24v_a', 'voltage_24v_v',
           'voltage_5v_v', 'temperature_c', 'pump_speed_rpm', 'feedback_valid',
           'response_age', 'connected', 'faulted', 'sample_sequence',
           'applied_sequence', 'rejected_sequence', 'recovery_sequence',
           'recovery_success', 'error_code', 'command_owner')


def control_description(xml, model, resource, parameters):
    """Add logical channel interfaces without adding a physical joint or link."""
    robot = ET.fromstring(xml)
    if robot.findall('ros2_control'):
        raise ValueError('Vacuum description already contains a hardware configuration')
    control = ET.SubElement(robot, 'ros2_control', name=resource+'_system', type='system')
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'onrobot_gripper_hardware/OnRobotVacuumSystem'
    for key, value in {'model': model, **parameters}.items():
        ET.SubElement(hardware, 'param', name=key).text = str(value)
    gpio = ET.SubElement(control, 'gpio', name=resource)
    for name in _COMMANDS:
        ET.SubElement(gpio, 'command_interface', name=name)
    for name in _STATES:
        ET.SubElement(gpio, 'state_interface', name=name)
    return ET.tostring(robot, encoding='unicode')


def _nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    model, prefix, namespace = value('model'), value('prefix'), value('namespace')
    if model == 'vg10':
        from onrobot_gripper_description.vg10_configuration import ARMS, description, resolve, validate_names
        angles = {a: float(value(a+'_deg')) for a in ARMS if value(a+'_deg') != 'auto'}
        resolved = resolve('sixteen_30' if value('layout') == 'auto' else value('layout'),
                           configuration=value('configuration') or None, arm_angles_deg=angles,
                           cup_size_mm=value('cup_size_mm'))
    elif model == 'vgc10':
        from onrobot_gripper_description.vacuum_configuration import description, resolve, validate_names
        resolved = resolve('three_40_adapter' if value('layout') == 'auto' else value('layout'),
                           configuration=value('configuration') or None,
                           adapter_rotation_deg=value('adapter_rotation_deg'), cup_size_mm=value('cup_size_mm'))
    else:
        raise ValueError('Vacuum control requires model:=vg10 or vgc10')
    validate_names(prefix, namespace)
    resource = prefix+'vacuum'
    xml = control_description(description(resolved, prefix=prefix), model, resource,
        {name: value(name) for name in ('transport', 'host', 'port', 'serial_device', 'baud_rate',
                                       'slave_id', 'timeout_ms', 'poll_period_ms', 'state_timeout_ms')})
    params = {'robot_description': ParameterValue(xml, value_type=str)}
    zeros = {'zeros.'+prefix+j['name']: j['initial_position_rad'] for j in resolved.get('joints', [])}
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    # Passive arm positions are configured by the user, never commanded by the vacuum controller.
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=namespace,
             parameters=[params], remappings=remappings, output='screen'),
        Node(package='joint_state_publisher', executable='joint_state_publisher', namespace=namespace,
             parameters=[params, zeros], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node', namespace=namespace,
             parameters=[params, {'update_rate': 100,
                 'vacuum_controller.type': 'onrobot_gripper_controllers/VacuumController'}], output='screen'),
        Node(package='controller_manager', executable='spawner', namespace=namespace,
             arguments=['vacuum_controller', '--controller-manager', 'controller_manager',
                        '--controller-ros-args', '--ros-args -p model:='+model+' -p resource:='+resource],
             output='screen'),
    ]
    if value('start_rviz') == 'true':
        share = Path(get_package_share_directory('onrobot_gripper_rviz_plugins'))
        nodes.append(Node(package='rviz2', executable='rviz2', namespace=namespace,
            arguments=['-d', str(share/'rviz/vacuum_control.rviz'), '-f', prefix+model+'_mount'],
            remappings=remappings, output='screen'))
    return nodes


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('start_rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('model', default_value='vg10', choices=['vg10', 'vgc10']),
        DeclareLaunchArgument('host', default_value='192.168.1.1'),
        DeclareLaunchArgument('port', default_value='502'),
        DeclareLaunchArgument('transport', default_value='tcp', choices=['tcp', 'rtu']),
        DeclareLaunchArgument('serial_device', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud_rate', default_value='115200', choices=['115200', '1000000']),
        DeclareLaunchArgument('slave_id', default_value='65', choices=['65', '66', '67']),
        DeclareLaunchArgument('timeout_ms', default_value='250', description='Device request timeout in ms'),
        DeclareLaunchArgument('poll_period_ms', default_value='50', description='Delay between feedback requests in ms'),
        DeclareLaunchArgument('state_timeout_ms', default_value='500', description='Maximum age of a device response in ms'),
        DeclareLaunchArgument('layout', default_value='auto', description='Stock cup layout or custom; auto selects the model default'),
        DeclareLaunchArgument('configuration', default_value='', description='Layout YAML for layout:=custom'),
        DeclareLaunchArgument('cup_size_mm', default_value='auto', choices=['auto', '15', '30', '40']),
        DeclareLaunchArgument('adapter_rotation_deg', default_value='auto', choices=['auto', '0', '90']),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('prefix', default_value=''),
    ]
    from onrobot_gripper_description.vg10_configuration import ARMS
    arguments.extend(DeclareLaunchArgument(a+'_deg', default_value='auto',
        description='Manual VG10 arm angle in degrees, 0-270') for a in ARMS)
    return LaunchDescription([*arguments, OpaqueFunction(function=_nodes)])
