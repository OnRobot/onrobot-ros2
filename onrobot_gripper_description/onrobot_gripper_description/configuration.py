"""Resolve once offline, then build a description from validated consumer data.

All numerical contact maps belong to the C++ profile library. This module only
adapts the resulting data to Xacro/URDF; it never opens a device connection.
"""
from pathlib import Path
import subprocess
import copy
import xml.etree.ElementTree as ET

import xacro
import yaml


def resolve(*, model='', configuration='', mounting='', fingertip='', extension='', prefix=None):
    if prefix is None:
        from ament_index_python.packages import get_package_prefix
        prefix = get_package_prefix('onrobot_gripper_description')
    command = [str(Path(prefix) / 'bin/resolve_tool_configuration')]
    if model:
        command += ['--model', model]
    if configuration:
        command += ['--file', configuration]
    if mounting:
        command += ['--mounting', mounting]
    if fingertip:
        command += ['--fingertip', fingertip]
    if extension:
        command += ['--extension', extension]
    result = subprocess.run(command, capture_output=True, text=True, timeout=15)
    if result.returncode:
        raise ValueError(result.stderr.strip())
    return yaml.safe_load(result.stdout)


def _triple(values):
    return ' '.join(format(value, '.17g') for value in values)


def resolve_for_launch(context, *, model, configuration='', mounting='', fingertip='', extension=''):
    """Share one resolution across included launch files in this launch context."""
    key = (model, str(Path(configuration).resolve()) if configuration else '', mounting, fingertip, extension)
    if not hasattr(context, '_onrobot_resolved_tools'):
        context._onrobot_resolved_tools = {}
    if key not in context._onrobot_resolved_tools:
        context._onrobot_resolved_tools[key] = resolve(model=model, configuration=configuration,
                                                      mounting=mounting, fingertip=fingertip, extension=extension)
    # Consumers cannot mutate another consumer's snapshot.
    return copy.deepcopy(context._onrobot_resolved_tools[key])


def description_two_finger(resolved, mappings, *, prefix='', parent='', model_share=None):
    """Build a configured 2FG description. Custom shapes replace stock tips."""
    model = resolved['model']
    if model not in ('2fg7', '2fg14'):
        raise ValueError('Configured descriptions support 2FG7 and 2FG14 only')
    conventional = mappings.get('isaac_controller', 'joint_drive') == 'conventional'
    if conventional:
        mounting = resolved.get('mounting')
        fingertip = resolved.get('fingertip')
        aluminum = model == '2fg7' and fingertip == 'standard_aluminum'
        if (mappings.get('backend') != 'isaac' or mounting not in ('outward', 'inward')
                or not (aluminum or fingertip == 'standard_silicone') or 'attachments' in resolved
                or resolved.get('extension', 'none') != 'none'):
            raise ValueError('Unsupported conventional Isaac 2FG assembly')
        stock = resolve(model=model, mounting=mounting, fingertip=fingertip)
        if any(resolved.get(key) != stock[key] for key in
               ('assembly_hash', 'resources', 'planning_profile', 'consumer_parameters', 'capabilities')):
            raise ValueError('Conventional Isaac requires unchanged standard 2FG geometry')
    real = mappings.get('backend', 'real') == 'real'
    settings = resolved.get('device_settings', {})
    if real and not all(key in settings for key in ('finger_length_m', 'finger_height_m', 'fingertip_offset_m')):
        raise ValueError('Real hardware assembly control requires explicit finger length, height and tip offset settings')
    policy = mappings.get('configuration_mismatch_policy', 'update')
    if policy not in ('update', 'reject'):
        raise ValueError('configuration_mismatch_policy must be update or reject')
    if not resolved['capabilities']['task_control']:
        raise ValueError('This configuration has no contact map for aperture control')
    if model_share is None:
        from ament_index_python.packages import get_package_share_directory
        model_share = get_package_share_directory(f'onrobot_{model}')
    params = dict(mappings)
    params['fingertip_orientation'] = resolved['mounting']
    params['use_standard_fingertips'] = 'true' if 'fingertip' in resolved else 'false'
    # Explicit per-invocation choices, not mutation of Xacro's global defaults.
    root = ET.Element('robot', {'name': f'onrobot_{model}', 'xmlns:xacro': 'http://www.ros.org/wiki/xacro'})
    macro = 'onrobot_2fg7_realmesh' if model == '2fg7' else 'onrobot_2fg14_realmesh'
    ET.SubElement(root, 'xacro:include', {'filename': str(Path(model_share) /
                    f'urdf/{macro}_macro.xacro')})
    ET.SubElement(root, f'xacro:{macro}', {
        'prefix': prefix, 'parent': parent,
        'fingertip_orientation': resolved['mounting'],
        'use_standard_fingertips': params['use_standard_fingertips'],
    })
    if model == '2fg7':
        root[-1].set('fingertip_material', 'aluminum' if
                    resolved.get('fingertip') == 'standard_aluminum' else 'silicone')
    else:
        # Unlike 2FG7's control include, this macro has instance-local transport
        # parameters. Xacro argument mappings do not override those defaults.
        for name in ('backend', 'host', 'port', 'transport', 'serial_device',
                     'baud_rate', 'rtu_parity', 'slave_id', 'connect_timeout_ms',
                     'read_timeout_ms', 'write_timeout_ms'):
            if name in params:
                root[-1].set(name, params[name])
    document = xacro.parse(ET.tostring(root, encoding='unicode'))
    xacro.process_doc(document, mappings=params)
    tree = ET.fromstring(document.toxml())
    # Use the exact bytes hashed by the resolver, also across isolated prefixes.
    resource_roles = (
        {'base_link.dae': 'body', 'base_link_low.dae': 'body_low',
         'base_link.STL': 'body_collision', 'finger_base_link.STL': 'finger_base',
         'silicone_fingertip_link.dae': 'fingertip_visual',
         'silicone_fingertip_link.STL': 'fingertip_collision',
         'aluminum_fingertip_link.dae': 'fingertip_visual',
         'aluminum_fingertip_link.STL': 'fingertip_collision'}
        if model == '2fg7' else
        {'base_link.dae': 'body', 'base_link.STL': 'body_collision',
         'finger_base_link.STL': 'finger_base', 'fingertip_link.dae': 'fingertip_visual',
         'fingertip_link.STL': 'fingertip_collision'})
    for mesh in tree.findall('.//geometry/mesh'):
        role = resource_roles.get(Path(mesh.get('filename')).name)
        path = resolved.get('resources', {}).get(role)
        if path:
            mesh.set('filename', Path(path).as_uri())
    p = resolved['consumer_parameters']
    for name in ('finger_stroke', 'left_finger_base_joint'):
        limit = tree.find(f"joint[@name='{prefix}{name}']/limit")
        limit.set('lower', str(p['physical_min']))
        limit.set('upper', str(p['physical_max']))
    hardware = tree.find('ros2_control/hardware')
    if conventional:
        hardware.find('plugin').text = 'onrobot_gripper_hardware/OnRobotIsaacConventionalSystem'
        configuration = ('aluminum_' if aluminum else 'standard_') + mounting
        ET.SubElement(hardware, 'param', name='isaac_conventional_configuration').text = configuration
        task = tree.find(f"ros2_control/gpio[@name='{prefix}grip_stroke']")
        ET.SubElement(task, 'command_interface', name='conventional_speed_percent')
    values = {
        'task_min_m': p['task_min_m'], 'task_max_m': p['task_max_m'],
        'fake_task_min_m': p['task_min_m'], 'fake_task_max_m': p['task_max_m'],
        'geometry_aperture_at_zero_m': p['geometry_aperture_at_zero_m'],
        'physical_min_m': p['physical_min'], 'physical_max_m': p['physical_max'],
        'raw_linear_min_mm': p['raw_linear_min_mm'],
        'raw_linear_max_mm': p['raw_linear_max_mm'],
        # Safe travel limits restrict commands; they do not change the scale
        # between raw mechanism feedback and the physical finger joint.
        'finger_joint_upper_m': resolved['planning_profile']['joint_coordinate']['maximum'],
    }
    if params['backend'] == 'isaac':
        # The existing affine adapter takes endpoints of its usable interval.
        # The full raw stroke remains unchanged in the authoritative profile.
        values['raw_linear_min_mm'] = p['mechanism_at_physical_min'] * 1000
        values['raw_linear_max_mm'] = p['mechanism_at_physical_max'] * 1000
    if not real and resolved['capabilities'].get('internal_span_mapping', False):
        # Difference comes from explicit contact maps, never stock tip guesses.
        values['internal_span_offset_m'] = p['internal_span_at_zero_m'] - p['geometry_aperture_at_zero_m']
        task = tree.find(f"ros2_control/gpio[@name='{prefix}grip_stroke']")
        for name in ('contact_span_source', 'internal_span', 'internal_span_valid',
                     'internal_limits_valid', 'minimum_internal_span', 'maximum_internal_span'):
            if task.find(f"state_interface[@name='{name}']") is None:
                ET.SubElement(task, 'state_interface', name=name)
    if resolved['capabilities'].get('internal_span_mapping', False):
        task = tree.find(f"ros2_control/gpio[@name='{prefix}grip_stroke']")
        for name in ('internal_span', 'conventional_grip_direction'):
            if task.find(f"command_interface[@name='{name}']") is None:
                ET.SubElement(task, 'command_interface', name=name)
    for key, value in values.items():
        element = hardware.find(f"param[@name='{key}']")
        if element is None:
            element = ET.SubElement(hardware, 'param', name=key)
        element.text = format(value, '.17g')
    if real:
        for key, value in settings.items():
            ET.SubElement(hardware, 'param', name='requested_' + key).text = format(value, '.17g')
        ET.SubElement(hardware, 'param', name='requested_finger_mounting').text = resolved['mounting']
        ET.SubElement(hardware, 'param', name='configuration_mismatch_policy').text = policy
    _append_custom_attachments(tree, resolved, prefix)
    return ET.tostring(tree, encoding='unicode')


def _append_custom_attachments(tree, resolved, prefix):
    """Shared rigid-attachment consumer; mount transforms belong to each model."""
    for side, spec in resolved.get('attachments', {}).items():
        name = f'{prefix}{side}_custom_finger'
        link = ET.SubElement(tree, 'link', name=name)
        for kind in ('visual', 'collision'):
            item = ET.SubElement(link, kind)
            geometry = ET.SubElement(item, 'geometry')
            if spec['shape'] == 'box':
                ET.SubElement(geometry, 'box', size=_triple(spec['size_m']))
            else:
                ET.SubElement(geometry, 'mesh', filename=Path(spec['mesh']).as_uri())
            if kind == 'visual':
                material = ET.SubElement(item, 'material', name=f'{name}_material')
                ET.SubElement(material, 'color', rgba='0.49 0.53 0.56 1')
        if 'mass_kg' in spec:
            mass = spec['mass_kg']; x, y, z = spec['size_m']
            inertial = ET.SubElement(link, 'inertial')
            ET.SubElement(inertial, 'mass', value=str(mass))
            ET.SubElement(inertial, 'inertia', ixx=str(mass*(y*y+z*z)/12),
                          iyy=str(mass*(x*x+z*z)/12), izz=str(mass*(x*x+y*y)/12),
                          ixy='0', ixz='0', iyz='0')
        joint = ET.SubElement(tree, 'joint', name=f'{name}_joint', type='fixed')
        ET.SubElement(joint, 'parent', link=f'{prefix}{side}_finger_mount')
        ET.SubElement(joint, 'child', link=name)
        ET.SubElement(joint, 'origin', xyz=_triple(spec['xyz_m']), rpy=_triple(spec['rpy_rad']))


def description_2fg7(resolved, mappings, *, prefix='', parent='', model_share=None):
    """Compatibility entry point for the 2FG7 description consumer."""
    if resolved['model'] != '2fg7':
        raise ValueError('description_2fg7 requires a 2FG7 configuration')
    return description_two_finger(resolved, mappings, prefix=prefix, parent=parent,
                                  model_share=model_share)


def description_2fg14(resolved, mappings, *, prefix='', parent='', model_share=None):
    """Build a configured 2FG14 description from its own preset and meshes."""
    if resolved['model'] != '2fg14':
        raise ValueError('description_2fg14 requires a 2FG14 configuration')
    return description_two_finger(resolved, mappings, prefix=prefix, parent=parent,
                                  model_share=model_share)


def conventional_rg_configuration(resolved):
    """Adapt the selected canonical RG profile to the native articulation stops."""
    import math
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    model = resolved['model']
    if (model not in ('rg2', 'rg6') or resolved.get('mounting') != 'inward' or
            resolved.get('fingertip') not in ('standard_rubber', 'x_rubber') or
            resolved.get('extension', 'none') != 'none' or 'attachments' in resolved):
        raise ValueError('Conventional Isaac requires inward standard or X rubber RG fingertips without extensions')
    fingertip = resolved['fingertip']
    stock = resolve(model=model, mounting='inward', fingertip=fingertip)
    if any(resolved.get(key) != stock.get(key) for key in
           ('kind', 'assembly_hash', 'resources', 'planning_profile', 'consumer_parameters', 'capabilities')):
        raise ValueError('Conventional Isaac requires unchanged RG fingertip geometry')
    x_tip = fingertip == 'x_rubber'
    if x_tip and stock['assembly_hash'] != {
            'rg2': '98306afa40369e5c6895374c104805d0f71d40293b3b3950088d821e15791112',
            'rg6': '73fa695f43c68ee7c4f9a6eaf9feef6cf6bf3d24df5704a2d6e6c1c7f36cbe7b'}[model]:
        raise ValueError('Conventional Isaac requires the canonical RG X assembly')
    filename = f'{model}_x_inward.yaml' if x_tip else f'{model}.yaml'
    profile_path = Path(get_package_share_directory('onrobot_gripper_description')) / 'config/planning_profiles' / filename
    resolver = Path(get_package_prefix('onrobot_gripper_description')) / 'bin/resolve_gripper_profile'
    upper = math.radians(68.3424072265625 if model == 'rg6' else 70.05999755859375)
    options = ['--isaac-rg-x'] if x_tip else ['--maximum-joint', str(upper)]
    result = subprocess.run([str(resolver), '--profile', str(profile_path), *options],
                            check=True, capture_output=True, text=True, timeout=5)
    bounded = copy.deepcopy(resolved)
    profile = yaml.safe_load(result.stdout)
    bounded['planning_profile'] = profile
    p = bounded['consumer_parameters']
    p.update(task_min_m=profile['safe_aperture']['minimum'], task_max_m=profile['safe_aperture']['maximum'],
             physical_min=profile['safe_q_domain']['minimum'], physical_max=profile['safe_q_domain']['maximum'])
    for endpoint in ('min', 'max'):
        p['mechanism_at_physical_' + endpoint] = (
            profile['law']['scale'] * p['physical_' + endpoint] + profile['law']['theta_reference'])
    return bounded


def description_rg(resolved, mappings, *, prefix='', parent='', model_share=None):
    """Build RG CAD with the same contact map used by fake/Isaac and planning."""
    model = resolved['model']
    if model not in ('rg2', 'rg6'):
        raise ValueError('Configured RG description requires RG2 or RG6')
    conventional = mappings.get('isaac_controller', 'joint_drive') == 'conventional'
    if conventional:
        if mappings.get('backend') != 'isaac':
            raise ValueError('Conventional Isaac requires backend:=isaac')
        resolved = conventional_rg_configuration(resolved)
    real = mappings.get('backend', 'real') == 'real'
    settings = resolved.get('device_settings', {})
    if real and 'fingertip_offset_m' not in settings:
        raise ValueError('Real RG assembly control requires an explicit fingertip '
                         'offset for device-setting reconciliation')
    policy = mappings.get('configuration_mismatch_policy', 'update')
    if policy not in ('update', 'reject'):
        raise ValueError('configuration_mismatch_policy must be update or reject')
    extension = resolved.get('extension', 'none')
    custom = 'fingertip' not in resolved
    if not resolved['capabilities']['task_control']:
        raise ValueError('This configuration has no contact map for aperture control')
    if not custom and (resolved.get('fingertip') not in ('standard_rubber','x_rubber') or
            resolved['mounting'] != 'inward'):
        raise ValueError('Configured RG descriptions require inward standard/X tips or custom attachments')
    shape = 'x' if resolved.get('fingertip') == 'x_rubber' else 'standard'
    variant = (extension[:-2] + '_' if extension != 'none' else '') + shape
    if model_share is None:
        from ament_index_python.packages import get_package_share_directory
        model_share = get_package_share_directory(f'onrobot_{model}')
    macro = f'onrobot_{model}_realmesh'
    root = ET.Element('robot', name=f'onrobot_{model}',
                      attrib={'xmlns:xacro': 'http://www.ros.org/wiki/xacro'})
    ET.SubElement(root, 'xacro:include', filename=str(Path(model_share) /
                  f'urdf/{macro}_macro.xacro'))
    call = ET.SubElement(root, f'xacro:{macro}', prefix=prefix, parent=parent,
                         fingertip_material=variant, fingertip_orientation='inwards',
                         use_standard_fingertips='false' if custom else 'true')
    for key in ('backend', 'host', 'port', 'transport', 'serial_device', 'baud_rate',
                'rtu_parity', 'slave_id', 'connect_timeout_ms', 'read_timeout_ms',
                'write_timeout_ms', 'realtime_update_rate_hz', 'default_force_n'):
        if key in mappings:
            call.set(key, mappings[key])
    if conventional:
        call.set('default_force_n', mappings.get('default_force_n', '10.0'))
    document = xacro.parse(ET.tostring(root, encoding='unicode'))
    xacro.process_doc(document, mappings=dict(mappings))
    tree = ET.fromstring(document.toxml())
    for mesh in tree.findall('.//geometry/mesh'):
        name = Path(mesh.get('filename')).name
        if name == f'fingertip_{variant}_link.dae':
            path=resolved.get('resources',{}).get('fingertip_visual')
            if path: mesh.set('filename', Path(path).as_uri())
        elif name == f'fingertip_{variant}_link.STL':
            path=resolved.get('resources',{}).get('fingertip_collision')
            if path: mesh.set('filename', Path(path).as_uri())
    p = resolved['consumer_parameters']
    for joint, low, high in [('finger_joint', p['physical_min'], p['physical_max']),
                             ('left_outer_proximal_finger_joint', p['physical_min'], p['physical_max'])]:
        limit = tree.find(f"joint[@name='{prefix}{joint}']/limit")
        limit.set('lower', str(low)); limit.set('upper', str(high))
    hardware = tree.find('ros2_control/hardware')
    if conventional:
        hardware.find('plugin').text = 'onrobot_gripper_hardware/OnRobotIsaacConventionalSystem'
        ET.SubElement(hardware, 'param', name='isaac_conventional_configuration').text = (
            'x_rg' if shape == 'x' else 'standard_rg')
        ET.SubElement(tree.find('ros2_control/gpio'), 'state_interface', name='diagnostic_conventional_default_force_n')
    values = {'task_min_m': p['task_min_m'], 'task_max_m': p['task_max_m'],
              'fake_task_min_m': p['task_min_m'], 'fake_task_max_m': p['task_max_m'],
              'physical_min_m': p['physical_min'], 'physical_max_m': p['physical_max'],
              'visual_finger_joint_upper_rad': p['physical_max'],
              'assembly_profile_yaml': yaml.safe_dump(resolved['planning_profile'])}
    if real:
        values.update(configuration_mismatch_policy=policy,
                      requested_fingertip_offset_m=settings['fingertip_offset_m'],
                      safe_width_min_mm=p['task_min_m']*1000,
                      safe_width_max_mm=p['task_max_m']*1000)
    for key, value in values.items():
        item = hardware.find(f"param[@name='{key}']")
        if item is None:
            item = ET.SubElement(hardware, 'param', name=key)
        item.text = str(value)
    _append_custom_attachments(tree, resolved, prefix)
    return ET.tostring(tree, encoding='unicode')


def description_configured(resolved, mappings, **kwargs):
    consumer = description_rg if resolved['model'] in ('rg2', 'rg6') else description_two_finger
    return consumer(resolved, mappings, **kwargs)


class ConfiguredGripperDescription:
    """Cached launch substitution: resolve/build once for a parallel gripper."""

    @staticmethod
    def create(xacro_path, mappings, model):
        from launch.substitution import Substitution
        from launch.substitutions import LaunchConfiguration
        from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions

        class Description(Substitution):
            def __init__(self):
                super().__init__()
                self.cached = None
                self.resolved = None

            def perform(self, context):
                if self.cached is not None:
                    return self.cached
                args = {key: perform_substitutions(context, normalize_to_list_of_substitutions(value))
                        for key, value in mappings.items()}
                args['configuration_mismatch_policy'] = LaunchConfiguration(
                    'configuration_mismatch_policy', default='update').perform(context)
                selections = {key: LaunchConfiguration(key, default='').perform(context)
                              for key in ('tool_configuration', 'mounting', 'fingertip', 'extension')}
                if args.get('isaac_controller') == 'conventional':
                    if model not in ('2fg7', '2fg14', 'rg2', 'rg6') or args.get('backend') != 'isaac' or selections['tool_configuration'] or selections['extension']:
                        raise ValueError('Conventional Isaac requires a supported standard 2FG or RG assembly')
                    selections['mounting'] = selections['mounting'] or ('inward' if model.startswith('rg') else 'outward')
                    selections['fingertip'] = selections['fingertip'] or ('standard_rubber' if model.startswith('rg') else 'standard_silicone')
                if any(selections.values()):
                    path = perform_substitutions(context, normalize_to_list_of_substitutions(xacro_path))
                    required_wrapper = f'realmesh_onrobot_{model}.urdf.xacro'
                    if Path(path).name != required_wrapper:
                        raise ValueError(f'Assembly configuration requires '
                                         f'description_xacro:={required_wrapper}')
                    self.resolved = resolve_for_launch(context, model=model,
                        configuration=selections['tool_configuration'],
                        mounting=selections['mounting'], fingertip=selections['fingertip'],
                        extension=selections['extension'])
                    self.cached = description_configured(self.resolved, args)
                else:
                    path = perform_substitutions(context, normalize_to_list_of_substitutions(xacro_path))
                    self.cached = xacro.process_file(path, mappings=args).toxml()
                return self.cached

        return Description()


ConfiguredTwoFingerDescription = ConfiguredGripperDescription


class Configured2fg7Description:
    """Compatibility wrapper for existing 2FG7 launch consumers."""

    @staticmethod
    def create(xacro_path, mappings):
        return ConfiguredTwoFingerDescription.create(xacro_path, mappings, '2fg7')


class Configured2fg14Description:
    """Launch substitution for the 2FG14 configured-description path."""

    @staticmethod
    def create(xacro_path, mappings):
        return ConfiguredTwoFingerDescription.create(xacro_path, mappings, '2fg14')
