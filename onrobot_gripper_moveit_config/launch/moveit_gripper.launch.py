"""Run MoveIt move_group against the standard OnRobot gripper action."""

from pathlib import Path
import subprocess
import yaml

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import get_package_prefix

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

from moveit_configs_utils import MoveItConfigsBuilder
from onrobot_gripper_description.three_finger_configuration import resolve as resolve_three
from onrobot_gripper_description.configuration import resolve_for_launch, description_configured, conventional_rg_configuration


_MODELS = {
    '3fg15': ('onrobot_3fg15', 'onrobot_3fg15', 'realmesh_onrobot_3fg15.urdf.xacro'),
    '3fg25': ('onrobot_3fg25', 'onrobot_3fg25', 'realmesh_onrobot_3fg25.urdf.xacro'),
    '2fg7': (
        'onrobot_2fg7', 'onrobot_2fg7',
        'realmesh_onrobot_2fg7.urdf.xacro'),
    '2fg14': (
        'onrobot_2fg14', 'onrobot_2fg14',
        'realmesh_onrobot_2fg14.urdf.xacro'),
    'rg2': ('onrobot_rg2', 'onrobot_rg2', 'realmesh_onrobot_rg2.urdf.xacro'),
    'rg6': ('onrobot_rg6', 'onrobot_rg6', 'realmesh_onrobot_rg6.urdf.xacro'),
}


def _launch_model(context):
    model = LaunchConfiguration('model').perform(context)
    robot_side_qc = LaunchConfiguration('robot_side_qc', default='true').perform(context)
    if robot_side_qc == 'false' and model != 'rg2':
        raise ValueError('This MoveIt launch supports robot_side_qc:=false for RG2')
    qc_arguments = {'robot_side_qc': robot_side_qc} if model == 'rg2' else {}
    package, robot_name, xacro_name = _MODELS[model]
    backend = LaunchConfiguration('backend').perform(context)
    direction = LaunchConfiguration('grip_direction').perform(context)
    host = LaunchConfiguration('host').perform(context)
    port = LaunchConfiguration('port').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    three = model.startswith('3fg')
    selection = LaunchConfiguration('isaac_controller', default='joint_drive').perform(context)
    conventional = selection == 'conventional'
    if conventional and (model not in ('2fg7', '2fg14', 'rg2', 'rg6') or backend != 'isaac' or direction != 'external'):
        raise ValueError('Conventional Isaac requires standard 2FG or rubber RG external control')
    if backend == 'isaac' and not three and not conventional:
        raise ValueError('Parallel MoveIt Isaac requires isaac_controller:=conventional')
    physical_joint = 'finger_angle' if three else 'finger_stroke' if model.startswith('2fg') else 'finger_joint'
    selections = {name: LaunchConfiguration(name).perform(context)
                  for name in ('tool_configuration', 'mounting', 'fingertip', 'extension')}
    if conventional:
        if selections['tool_configuration'] or selections['extension']:
            raise ValueError('Conventional Isaac requires standard fingers')
        selections['mounting'] = selections['mounting'] or ('inward' if model.startswith('rg') else 'outward')
        selections['fingertip'] = selections['fingertip'] or ('standard_rubber' if model.startswith('rg') else 'standard_silicone')
    assembly = None
    profile_path = Path(get_package_share_directory('onrobot_gripper_description')) / 'config/planning_profiles' / f'{model}.yaml'
    resolver = Path(get_package_prefix('onrobot_gripper_description')) / 'bin/resolve_gripper_profile'
    stock = None
    if three:
        if any(selections.values()):
            raise ValueError('Use fingertip_position and fingertip_material for stock 3FG selections')
        stock = resolve_three(model, LaunchConfiguration('fingertip_position').perform(context),
                              LaunchConfiguration('fingertip_material').perform(context))
        profile = {'safe_q_domain': {
            'minimum': stock['geometry']['visual_angle_minimum_rad'],
            'maximum': stock['geometry']['visual_angle_maximum_rad']}}
    elif any(selections.values()):
        if backend != 'fake' and not conventional:
            raise ValueError('Configured MoveIt assemblies currently support fake only')
        assembly = resolve_for_launch(context, model=model, configuration=selections['tool_configuration'],
                           mounting=selections['mounting'], fingertip=selections['fingertip'],
                           extension=selections['extension'])
        if not assembly['capabilities']['task_control'] or not assembly['capabilities']['collision_planning']:
            raise ValueError('MoveIt requires both a contact map and collision geometry')
        profile = (conventional_rg_configuration(assembly)['planning_profile']
                   if conventional and model.startswith('rg') else assembly['planning_profile'])
    else:
        resolved = subprocess.run([str(resolver), '--profile', str(profile_path)],
                                  check=True, capture_output=True, text=True, timeout=5)
        profile = yaml.safe_load(resolved.stdout)
    if not three and direction == 'internal' and (not assembly or not model.startswith('2fg') or
                                   not assembly['capabilities'].get('internal_span_mapping')):
        raise ValueError('Internal planning requires an explicit 2FG outer-contact map')
    # YAML may encode an exact zero as an integer; MoveIt declares double bounds.
    safe_joint = {key: float(value) for key, value in profile['safe_q_domain'].items()}

    package_share = Path(get_package_share_directory(package))
    if three:
        controller_path = Path(get_package_share_directory('onrobot_gripper_demos')) / 'launch/three_finger_controllers.yaml'
        task_controller = 'diameter_controller'
    else:
        controller_path = (package_share / 'config/ros2_control_controllers.yaml'
                           if model.startswith('2fg') else
                           Path(get_package_share_directory('onrobot_gripper_controllers')) / 'config/rg.yaml')
        task_controller = ('internal_gripper_controller' if direction == 'internal' else 'gripper_controller')
    task_params = yaml.safe_load(controller_path.read_text())[
        '/**/' + task_controller]['ros__parameters']
    task_goal_tolerance_m = float(task_params.get('goal_tolerance', .003) if three else task_params['goal_tolerance'])
    if conventional:
        task_goal_tolerance_m = .0005
    goal_timeout_s = 20.0
    xacro_path = package_share / 'urdf' / xacro_name
    mappings = {'backend': backend, 'host': host, 'port': port, **qc_arguments}
    if not three:
        # Only move_group gets grouped meshes. The bringup description keeps its convex pieces.
        mappings['group_qc_collisions'] = LaunchConfiguration('group_qc_collisions', default='true').perform(context)
    stock_arguments = {}
    if three:
        stock_arguments = {
            'fingertip_position': str(stock['fingertip_position']),
            'fingertip_material': stock['fingertip_material'],
            'configuration_mismatch_policy': LaunchConfiguration('configuration_mismatch_policy').perform(context),
        }
        mappings.update(stock_arguments)
    moveit_config = (
        MoveItConfigsBuilder(
            robot_name,
            package_name='onrobot_gripper_moveit_config')
        .robot_description(
            file_path=xacro_path,
            mappings=mappings)
        .robot_description_semantic(
            file_path='config/onrobot_gripper.srdf.xacro',
            mappings={'robot_name': robot_name, 'model': model, 'physical_joint': physical_joint,
                      'custom_fingers': 'true' if assembly and 'attachments' in assembly else 'false',
                      'closed_position': str(safe_joint['minimum'])})
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .planning_pipelines(
            default_planning_pipeline='ompl', pipelines=['ompl'])
        .trajectory_execution(
            file_path='config/moveit_controllers.yaml',
            moveit_manage_controllers=False)
        .to_moveit_configs()
    )
    if assembly:
        moveit_config.robot_description = {'robot_description': description_configured(
            assembly, {**mappings, 'isaac_controller': selection})}
    # These are physical-joint planning limits, not device task-aperture limits.
    # Excluding overlap and unreachable targets never rescales the linkage.
    moveit_config.joint_limits = {'robot_description_planning': {'joint_limits': {
        physical_joint: {
            'has_position_limits': True,
            'min_position': safe_joint['minimum'],
            'max_position': safe_joint['maximum'],
            'has_velocity_limits': True,
            'max_velocity': 0.05 if model.startswith('2fg') else 0.5,
            'has_acceleration_limits': True,
            'max_acceleration': 0.5 if model.startswith('2fg') else 1.0,
        }}}}
    controller = moveit_config.trajectory_execution[
        'moveit_simple_controller_manager']['physical_gripper_controller']
    controller['joints'] = [physical_joint]
    controller['command_joint'] = physical_joint
    # The gripper executes a final position, not a timed trajectory. Its own
    # bounded action deadline covers force-dependent motion. Keep MoveIt's
    # outer timeout, but do not cancel at the faster planned trajectory time.
    controller['allowed_goal_duration_margin'] = goal_timeout_s

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('onrobot_gripper_demos' if three else 'onrobot_gripper_bringup'),
            '/launch/three_finger_showcase.launch.py' if three else '/launch/gripper.launch.py',
        ]),
        launch_arguments={
            'model': model,
            'backend': backend,
            'isaac_controller': selection,
            'host': host,
            'port': port,
            'namespace': namespace,
            'start_realtime_controller': 'false',
            'grip_direction': direction,
            **qc_arguments,
            **selections,
            **stock_arguments,
            'start_rviz': 'false',
        }.items())

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        namespace=namespace,
        parameters=[
            moveit_config.to_dict(),
            {
                'publish_robot_description_semantic': True,
                'allow_trajectory_execution': True,
                'publish_planning_scene': True,
                'publish_geometry_updates': True,
                'publish_state_updates': True,
                'publish_transforms_updates': True,
                'monitor_dynamics': False,
                'use_sim_time': backend == 'isaac',
            },
        ],
    )
    adapter = Node(
        package='onrobot_gripper_moveit_config', executable='physical_gripper_adapter',
        namespace=namespace, output='screen', parameters=[{
            **({'three_finger_configuration': yaml.safe_dump(stock)} if three else {
                **({'profile_yaml': yaml.safe_dump(profile)} if assembly else {'profile': str(profile_path)}),
                'profile_hash': profile['profile_hash']}),
            'task_goal_tolerance_m': task_goal_tolerance_m,
            'goal_timeout_s': goal_timeout_s,
            'use_sim_time': backend == 'isaac',
            'grip_direction': direction,
            **({'internal_span_offset_m': float(assembly['consumer_parameters']['internal_span_at_zero_m'] -
                                               assembly['consumer_parameters']['geometry_aperture_at_zero_m'])}
               if direction == 'internal' and not three else {}),
        }])
    return [bringup, adapter, move_group]


def generate_launch_description():
    """Declare the standalone MoveIt gripper example interface."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'model', default_value='2fg7', choices=list(_MODELS)),
        DeclareLaunchArgument('robot_side_qc', default_value='true', choices=['true', 'false'],
                              description='Include the robot-side Quick Changer on RG2'),
        DeclareLaunchArgument('group_qc_collisions', default_value='true', choices=['true', 'false'],
                              description='Group the fixed Quick Changer meshes for MoveIt only'),
        DeclareLaunchArgument('isaac_controller', default_value='joint_drive', choices=['joint_drive', 'conventional']),
        DeclareLaunchArgument(
            'backend', default_value='fake', choices=['real', 'fake', 'isaac']),
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='502'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('fingertip_position', default_value='auto', choices=['auto', '1', '2', '3']),
        DeclareLaunchArgument('fingertip_material', default_value='auto'),
        DeclareLaunchArgument('configuration_mismatch_policy', default_value='reject', choices=['reject', 'update']),
        DeclareLaunchArgument('grip_direction', default_value='external', choices=['external', 'internal']),
        DeclareLaunchArgument('tool_configuration', default_value=''),
        DeclareLaunchArgument('mounting', default_value=''),
        DeclareLaunchArgument('fingertip', default_value=''),
        DeclareLaunchArgument('extension', default_value=''),
        OpaqueFunction(function=_launch_model),
    ])
