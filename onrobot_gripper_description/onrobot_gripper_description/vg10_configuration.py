"""Resolve passive VG10 evaluation geometry, cup frames and per-link inertias.

Angles at the launch/CLI boundary are degrees. Resolved data and ROS joints use
radians. No device, actuator, pressure or vacuum behavior is provided.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import re
import tempfile

import yaml

from .vacuum_common import _add, _aggregate, _finite, _keys, _LayoutLoader, _mv, _vector, rotation, validate_frame_names

ARMS = ('a1', 'a2', 'b1', 'b2')


def validate_names(prefix='', namespace='', parent='', resolved=None):
    """Reject malformed names and any parent owned by this tool instance."""
    validate_frame_names(prefix, namespace, parent)
    owned = ['vg10_mount', 'vg10_body'] + ['vg10_'+a for a in ARMS]
    if resolved:
        owned += ['vg10_'+c['name']+suffix for c in resolved['cups'] for suffix in ('_mount', '_contact')]
    if parent and parent in [prefix+n for n in owned]:
        raise ValueError('parent must name a caller-owned link')


def _share(package_share):
    if package_share is not None:
        return Path(package_share)
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('onrobot_vg10'))


def _angle(value):
    result = _finite(value, 'arm angle in degrees')
    if not 0 <= result <= 270:
        raise ValueError('arm angles must be between 0 and 270 degrees')
    return math.radians(result)


def resolve(layout='sixteen_30', *, configuration=None, arm_angles_deg=None,
            cup_size_mm='auto', package_share=None):
    """Return unprefixed link-relative geometry and initial passive joint poses.

    Custom YAML selects existing ports, with one cup per port and an explicit
    size. Unsupported free poses, axes and unit fields are rejected. Clearance
    checks remain the application's responsibility for custom configurations.
    """
    share = _share(package_share)
    catalog = yaml.safe_load((share/'config/layouts.yaml').read_text())
    components = yaml.safe_load((share/'config/components.yaml').read_text())
    if configuration is not None:
        if layout != 'custom':
            raise ValueError('configuration requires layout=custom')
        spec = yaml.load(Path(configuration).read_text(), Loader=_LayoutLoader)
        _keys(spec, ('schema_version', 'model', 'units', 'arm_angles_deg', 'cups'),
              ('schema_version', 'model', 'units', 'arm_angles_deg', 'cups'), 'configuration')
        if type(spec['schema_version']) is not int or spec['schema_version'] != 1 or spec['model'] != 'vg10':
            raise ValueError('configuration requires schema_version: 1 and model: vg10')
        if spec['units'] != {'length': 'm', 'angle': 'deg'}:
            raise ValueError('input units must be length: m and angle: deg')
        if cup_size_mm != 'auto' or arm_angles_deg:
            raise ValueError('custom files own cup sizes and angles; leave launch overrides at auto')
    else:
        if not isinstance(layout, str) or layout not in catalog['layouts']:
            raise ValueError('layout must be ' + ', '.join(catalog['layouts']) + ', or custom with a configuration file')
        spec = copy.deepcopy(catalog['layouts'][layout])
        if cup_size_mm != 'auto' and str(cup_size_mm) != str(spec['size_mm']):
            raise ValueError(f'{layout} requires cup_size_mm={spec["size_mm"]}; use custom for other selections')
        spec['cups'] = [{'name': f'cup_{p}', 'port': p, 'size_mm': spec['size_mm']} for p in spec['ports']]
        if arm_angles_deg is not None:
            _keys(arm_angles_deg, ARMS, (), 'arm_angles_deg')
            spec['arm_angles_deg'].update(arm_angles_deg)
    _keys(spec['arm_angles_deg'], ARMS, ARMS, 'arm_angles_deg')
    angles = {name: _angle(spec['arm_angles_deg'][name]) for name in ARMS}
    if not isinstance(spec['cups'], list) or not 1 <= len(spec['cups']) <= 16:
        raise ValueError('cups must contain between 1 and 16 entries')
    cups, names, occupied = [], set(), set()
    for cup in spec['cups']:
        _keys(cup, ('name', 'port', 'size_mm'), ('name', 'port', 'size_mm'), 'cup')
        name, port, size = cup['name'], cup['port'], cup['size_mm']
        if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name) or name in names:
            raise ValueError('cup names must be unique identifiers containing letters, digits and underscores')
        if type(port) is not int or port not in catalog['ports'] or port in occupied:
            raise ValueError('port must be an unused integer from 1 through 16')
        if type(size) is not int or size not in catalog['cups']:
            raise ValueError('size_mm must be the integer 15, 30 or 40')
        names.add(name)
        occupied.add(port)
        seat = catalog['ports'][port]
        xyz = list(seat['xyz_m'])
        cups.append({'name': name, 'port': port, 'size_mm': size,
                     'link': seat['link'], 'channel': seat['channel'], 'xyz_m': xyz,
                     'rpy_rad': [0., 0., 0.], 'axis': [0, 0, 1],
                     'contact_xyz_m': _add(xyz, [0, 0, catalog['cup_top_from_fitting_m'] + catalog['cups'][size]['height_m']])})

    def estimated(key):
        return components[key]['volume_m3']*components[key]['density_kg_m3']

    basis = catalog['mass_basis']
    # Both mating halves share the existing provisional Quick Changer mass.
    qc_volume = sum(components[k]['volume_m3'] for k in ('quick_changer', 'quick_changer_robot'))
    arm_masses = 4*estimated('arm')
    body_mass = basis['tool_with_reference_attachments_kg'] - arm_masses - 16*(estimated('fitting')+estimated('cup_30'))
    if body_mass <= 0:
        raise ValueError('estimated attachments exceed the nominal tool mass')
    links = {n: {'name': n, 'parts': []} for n in ['vg10_body'] + ['vg10_'+a for a in ARMS]}

    def add(link, name, component, xyz=(0.,0.,0.)):
        part = copy.deepcopy(components[component])
        if component == 'body':
            mass = body_mass
        elif component in ('quick_changer', 'quick_changer_robot'):
            mass = basis['quick_changer_kg'] * part['volume_m3'] / qc_volume
        else:
            mass = estimated(component)
        part.update(name=name, component=component, xyz_m=list(xyz), rpy_rad=[0.,0.,0.], mass_kg=mass)
        links[link]['parts'].append(part)

    add('vg10_body', 'body', 'body')
    add('vg10_body', 'quick_changer', 'quick_changer')
    add('vg10_body', 'quick_changer_robot', 'quick_changer_robot')
    joints = []
    for arm in ARMS:
        link = 'vg10_'+arm
        add(link, 'arm', 'arm')
        hinge = catalog['arms'][arm]
        joints.append({'name': link+'_joint', 'parent': 'vg10_body', 'child': link,
                       'xyz_m': list(hinge['xyz_m']), 'rpy_rad': [0.,0.,hinge['yaw_rad']],
                       'axis': [0,0,-1], 'lower_rad': 0., 'upper_rad': 1.5*math.pi,
                       'initial_position_rad': angles[arm], 'friction_Nm': 6.,
                       'effort_limit_Nm': 0., 'velocity_limit_rad_s': 1.})
    for port, seat in catalog['ports'].items():
        if port not in occupied:
            add(seat['link'], f'plug_{port}', 'plug', seat['xyz_m'])
    for cup in cups:
        add(cup['link'], cup['name']+'_fitting', 'fitting', cup['xyz_m'])
        add(cup['link'], cup['name'], 'cup_'+str(cup['size_mm']),
            _add(cup['xyz_m'], [0,0,catalog['cup_top_from_fitting_m']]))
    assembled = []
    for link in links.values():
        if len({p['name'] for p in link['parts']}) != len(link['parts']):
            raise ValueError('cup names conflict with component names; choose different cup names')
        link['inertial'] = _aggregate(link['parts'])
        mass = link['inertial']
        joint = next((j for j in joints if j['child'] == link['name']), None)
        assembled.append({'mass_kg': mass['mass_kg'], 'center_m': mass['center_m'],
                          'unit_inertia_m2': [[v/mass['mass_kg'] for v in row] for row in mass['inertia_kg_m2']],
                          'xyz_m': joint['xyz_m'] if joint else [0,0,0],
                          'rpy_rad': [0,0,joint['rpy_rad'][2]-joint['initial_position_rad']] if joint else [0,0,0]})
    return {'schema_version': 1, 'model': 'vg10', 'evaluation_only': True,
            'units': {'length': 'm', 'angle': 'rad', 'mass': 'kg'}, 'layout': layout,
            'links': list(links.values()), 'joints': joints, 'cups': cups,
            'inertial': _aggregate(assembled), 'mass_basis': copy.deepcopy(basis)}


def description(resolved, *, prefix='', parent='', origin_xyz=(0,0,0), origin_rpy=(0,0,0), package_share=None):
    """Expand the portable snapshot through the public composition macro."""
    import xacro
    validate_names(prefix, parent=parent, resolved=resolved)
    xyz, rpy = _vector(origin_xyz, 'origin_xyz'), _vector(origin_rpy, 'origin_rpy')
    share = _share(package_share)
    with tempfile.TemporaryDirectory(prefix='onrobot-vg10-') as temporary:
        config = Path(temporary)/'resolved.yaml'
        config.write_text(yaml.safe_dump(resolved, sort_keys=False))
        return xacro.process_file(str(share/'urdf/onrobot_vg10.urdf.xacro'), mappings={
            'configuration': str(config), 'prefix': prefix, 'parent': parent,
            'origin_xyz': ' '.join(map(str, xyz)), 'origin_rpy': ' '.join(map(str, rpy)),
        }).toxml()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--layout', default='sixteen_30')
    parser.add_argument('--configuration', type=Path)
    for arm in ARMS:
        parser.add_argument('--'+arm+'-deg', type=float)
    parser.add_argument('--cup-size-mm', default='auto')
    parser.add_argument('--package-share', type=Path)
    parser.add_argument('--format', choices=('yaml','json','urdf'), default='yaml')
    parser.add_argument('--prefix', default='')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    try:
        validate_names(args.prefix)
        angles = {arm: getattr(args, arm+'_deg') for arm in ARMS if getattr(args, arm+'_deg') is not None}
        result = resolve(args.layout, configuration=args.configuration, arm_angles_deg=angles,
                         cup_size_mm=args.cup_size_mm, package_share=args.package_share)
        output = (description(result, prefix=args.prefix, package_share=args.package_share) if args.format == 'urdf'
                  else json.dumps(result, indent=2)+'\n' if args.format == 'json'
                  else yaml.safe_dump(result, sort_keys=False))
        if args.output:
            args.output.write_text(output)
        else:
            print(output, end='')
    except (ValueError, OSError, yaml.YAMLError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
