"""Resolve VGC10 evaluation geometry in SI units without a device connection.

The resolved component poses, cup frames and aggregate inertia are shared data
for description and asset consumers. They describe rigid geometry, not vacuum,
seal, force or payload behavior. FreeCAD is only needed to regenerate meshes.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import re
import tempfile

import yaml

from .vacuum_common import (
    _add, _aggregate, _finite, _keys, _LayoutLoader, _mv, _vector, rotation, validate_frame_names,
)


def validate_names(prefix='', namespace='', parent=''):
    """Validate explicit frame and ROS namespace names before starting nodes."""
    validate_frame_names(prefix, namespace, parent)
    if parent in (prefix + 'vgc10_mount', prefix + 'vgc10_body'):
        raise ValueError('parent must name a caller-owned link')


def _share(package_share):
    if package_share is not None:
        return Path(package_share)
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('onrobot_vgc10'))


def resolve(layout='three_40_adapter', *, configuration=None, adapter_rotation_deg='auto',
            cup_size_mm='auto', package_share=None):
    """Resolve a stock layout or a strict custom YAML file into portable data.

    Custom cup xyz/rpy values locate the fitting seat in the tool frame. Its +Z
    points away from the tool; cup contact frames are calculated from that pose.
    A named port supplies the pose and channel instead. Free poses require an
    explicit channel (A, B, A+B or unknown), and include no hose or support model.
    """
    share = _share(package_share)
    catalog = yaml.safe_load((share/'config/layouts.yaml').read_text())
    components = yaml.safe_load((share/'config/components.yaml').read_text())
    if configuration is not None:
        if layout != 'custom':
            raise ValueError('configuration requires layout=custom')
        spec = yaml.load(Path(configuration).read_text(), Loader=_LayoutLoader)
        _keys(spec, ('schema_version', 'model', 'units', 'mount', 'adapter_rotation_deg', 'cups'),
              ('schema_version', 'model', 'units', 'mount', 'adapter_rotation_deg', 'cups'), 'configuration')
        if type(spec['schema_version']) is not int or spec['schema_version'] != 1 or spec['model'] != 'vgc10':
            raise ValueError('configuration requires schema_version: 1 and model: vgc10')
        if spec['units'] != {'length': 'm', 'angle': 'rad'}:
            raise ValueError('configuration units must be length: m and angle: rad')
        if adapter_rotation_deg != 'auto' or cup_size_mm != 'auto':
            raise ValueError('custom files own cup sizes and adapter rotation; leave launch overrides at auto')
        spec = copy.deepcopy(spec)
    else:
        if layout not in catalog['layouts']:
            raise ValueError('layout must be ' + ', '.join(catalog['layouts']) + ', or custom with a configuration file')
        spec = copy.deepcopy(catalog['layouts'][layout])
        if cup_size_mm != 'auto' and str(cup_size_mm) != str(spec['size_mm']):
            raise ValueError(f'{layout} requires cup_size_mm={spec["size_mm"]}; use custom for other selections')
        spec['cups'] = [{'name': f'cup_{i+1}', 'size_mm': spec['size_mm'], 'port': port,
                         'extension_m': spec['extension_m']} for i,port in enumerate(spec['ports'])]
        if adapter_rotation_deg != 'auto':
            if str(adapter_rotation_deg) not in ('0', '90'):
                raise ValueError('adapter_rotation_deg must be auto, 0 or 90')
            spec['adapter_rotation_deg'] = int(adapter_rotation_deg)
    mount, degrees = spec['mount'], spec['adapter_rotation_deg']
    if mount not in ('body', 'adapter'):
        raise ValueError('mount must be body or adapter')
    if isinstance(degrees, bool) or not isinstance(degrees, (int, float)) or degrees not in (0, 90):
        raise ValueError('adapter_rotation_deg must be 0 or 90')
    if mount == 'body' and degrees != 0:
        raise ValueError('body mounting requires adapter_rotation_deg=0')
    cups = spec['cups']
    if not isinstance(cups, list) or not 1 <= len(cups) <= 7:
        raise ValueError('cups must contain between 1 and 7 entries')
    yaw = math.radians(degrees)
    ports = {name: _mv(rotation([0,0,yaw]), xyz) for name,xyz in catalog[mount+'_ports'].items()}
    joined = mount == 'adapter' and degrees == 90
    normalized, occupied, names = [], set(), set()
    for cup in cups:
        _keys(cup, ('name', 'size_mm', 'port', 'xyz_m', 'rpy_rad', 'channel', 'extension_m'),
              ('name', 'size_mm'), 'cup')
        name, size = cup['name'], cup['size_mm']
        if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name) or name in names:
            raise ValueError('cup names must be unique identifiers containing letters, digits and underscores')
        names.add(name)
        if type(size) is not int or size not in catalog['cups']:
            raise ValueError('size_mm must be the integer 15, 30 or 40')
        extension = _finite(cup.get('extension_m', 0), 'extension_m')
        if extension not in (0, .05):
            raise ValueError('extension_m must be 0 or 0.05')
        if 'port' in cup:
            if any(k in cup for k in ('xyz_m', 'rpy_rad', 'channel')):
                raise ValueError('a named port determines xyz_m, rpy_rad and channel; do not specify both')
            port = cup['port']
            if not isinstance(port, str) or port not in ports or port in occupied:
                raise ValueError('port must be an unused name from the selected mounting surface')
            occupied.add(port)
            xyz, rpy = ports[port], [0.,0.,yaw]
            channel = 'A+B' if joined else port[0].upper()
        else:
            if not all(k in cup for k in ('xyz_m', 'rpy_rad', 'channel')):
                raise ValueError('a free cup pose requires xyz_m, rpy_rad and channel')
            xyz, rpy, channel = _vector(cup['xyz_m'], 'xyz_m'), _vector(cup['rpy_rad'], 'rpy_rad'), cup['channel']
            if max(abs(v) for v in xyz) > 1 or max(abs(v) for v in rpy) > 2*math.pi:
                raise ValueError('custom poses require metres within +/-1 m and radians within +/-2*pi')
            if channel not in ('A', 'B', 'A+B', 'unknown'):
                raise ValueError('channel must be A, B, A+B or unknown')
            if joined and channel in ('A', 'B'):
                raise ValueError('the rotated adapter joins channels; use A+B or unknown')
            port = None
        if any(sum((a-b)**2 for a,b in zip(xyz, old['xyz_m'])) < 1e-12 for old in normalized):
            raise ValueError('cup fitting seats must have distinct positions')
        normalized.append({'name': name, 'size_mm': size, 'port': port, 'xyz_m': xyz,
                           'rpy_rad': rpy, 'channel': channel, 'extension_m': extension})

    def estimated(key):
        return components[key]['volume_m3']*components[key]['density_kg_m3']

    # Normalize the fixed body once against the reference assembly. Each other
    # layout changes only estimated attachment masses, not that fixed body mass.
    basis = catalog['mass_basis']
    # Both mating halves share the existing provisional Quick Changer mass.
    qc_volume = sum(components[k]['volume_m3'] for k in ('quick_changer', 'quick_changer_robot'))
    reference_attachments = estimated('adapter') + 4*estimated('plug') + 3*(estimated('fitting')+estimated('cup_40'))
    body_mass = basis['tool_with_reference_attachments_kg'] - reference_attachments
    if body_mass <= 0:
        raise ValueError('estimated reference attachments exceed the nominal tool mass')
    instances = []

    def add(identifier, component, xyz=(0.,0.,0.), rpy=(0.,0.,0.)):
        part = copy.deepcopy(components[component])
        if component == 'body':
            mass = body_mass
        elif component in ('quick_changer', 'quick_changer_robot'):
            mass = basis['quick_changer_kg'] * part['volume_m3'] / qc_volume
        else:
            mass = estimated(component)
        part.update(name=identifier, component=component, xyz_m=list(xyz), rpy_rad=list(rpy), mass_kg=mass)
        instances.append(part)

    add('body', 'body')
    add('quick_changer', 'quick_changer')
    add('quick_changer_robot', 'quick_changer_robot')
    if mount == 'adapter':
        add('adapter', 'adapter', (0,0,catalog['adapter_mount_z_m']), (0,0,catalog['adapter_cad_rotation_rad']+yaw))
    else:
        for port,xyz in ports.items():
            add('insert_'+port, 'port_insert', [xyz[0],xyz[1],catalog['body_insert_z_m']])
    for port,xyz in ports.items():
        if port not in occupied:
            add('plug_'+port, 'plug', xyz, (0,0,yaw))
    for cup in normalized:
        xyz, rpy, extension = cup['xyz_m'], cup['rpy_rad'], cup['extension_m']
        R = rotation(rpy)
        if extension:
            add(cup['name']+'_extension', 'extension_50', xyz, rpy)
        add(cup['name']+'_fitting', 'fitting', _add(xyz, _mv(R,[0,0,extension])), rpy)
        top = _add(xyz, _mv(R,[0,0,extension+catalog['cup_top_from_fitting_m']]))
        cup_type = catalog['cups'][cup['size_mm']]
        add(cup['name'], cup_type['component'], top, rpy)
        cup['contact_xyz_m'] = _add(top, _mv(R,[0,0,cup_type['height_m']]))
        cup['axis'] = _mv(R,[0,0,1])
    if len({part['name'] for part in instances}) != len(instances):
        raise ValueError('cup names conflict with component names; choose different cup names')
    return {'schema_version': 1, 'model': 'vgc10', 'evaluation_only': True,
            'units': {'length': 'm', 'angle': 'rad', 'mass': 'kg'}, 'layout': layout,
            'mount': mount, 'adapter_rotation_deg': degrees,
            'channel_mode': 'joined' if joined else 'separated',
            'cups': normalized, 'parts': instances, 'inertial': _aggregate(instances),
            'mass_basis': copy.deepcopy(basis)}


def description(resolved, *, prefix='', parent='', origin_xyz=(0,0,0), origin_rpy=(0,0,0), package_share=None):
    """Expand the public composition macro using the resolved snapshot."""
    import xacro
    validate_names(prefix, parent=parent)
    xyz, rpy = _vector(origin_xyz, 'origin_xyz'), _vector(origin_rpy, 'origin_rpy')
    share = _share(package_share)
    with tempfile.TemporaryDirectory(prefix='onrobot-vacuum-') as temporary:
        config = Path(temporary)/'resolved.yaml'
        config.write_text(yaml.safe_dump(resolved, sort_keys=False))
        return xacro.process_file(str(share/'urdf/onrobot_vgc10.urdf.xacro'), mappings={
            'configuration': str(config), 'prefix': prefix, 'parent': parent,
            'origin_xyz': ' '.join(map(str, xyz)), 'origin_rpy': ' '.join(map(str, rpy)),
        }).toxml()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--layout', default='three_40_adapter')
    parser.add_argument('--configuration', type=Path)
    parser.add_argument('--adapter-rotation-deg', default='auto')
    parser.add_argument('--cup-size-mm', default='auto')
    parser.add_argument('--package-share', type=Path)
    parser.add_argument('--format', choices=('yaml','json','urdf'), default='yaml')
    parser.add_argument('--prefix', default='')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    try:
        validate_names(args.prefix)
        result = resolve(args.layout, configuration=args.configuration,
                         adapter_rotation_deg=args.adapter_rotation_deg,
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
