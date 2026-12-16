"""Stock 3FG mounting, tip dimensions and diameter coordinates (SI units)."""

import math
from pathlib import Path

import yaml


def resolve(model, position='auto', fingertip='auto', *, catalog_path=None):
    """Resolve a stock assembly without connecting to a gripper.

    Diameters describe the inscribed circle at the tip centres or contact faces.
    Selecting an assembly does not prove that those fingers are physically fitted.
    """
    if catalog_path is None:
        from ament_index_python.packages import get_package_share_directory
        catalog_path = Path(get_package_share_directory('onrobot_gripper_description')) / (
            'config/three_finger_configurations.yaml')
    catalog = yaml.safe_load(Path(catalog_path).read_text(encoding='utf-8'))
    if model not in catalog['models']:
        raise ValueError('3FG configuration requires model 3fg15 or 3fg25')
    product = catalog['models'][model]
    position = str(product['default_position']) if position == 'auto' else str(position)
    if position not in ('1', '2', '3'):
        raise ValueError('fingertip_position must be auto, 1, 2 or 3')
    fingertip = product['default_tip'] if fingertip in ('', 'auto') else fingertip
    if fingertip not in product['tips']:
        raise ValueError(f'Unsupported {model} fingertip {fingertip!r}; choose '
                         + ', '.join(product['tips']))
    tip = product['tips'][fingertip]
    pivot = product['pivot_radius_m']
    arm = product['finger_length_m'] + (int(position) - 2.5) * product['mounting_step_m']
    offset = product['visual_angle_offset_rad']
    closed = offset - product['visual_closing_angles_rad'][position]
    opened = product['native_open_angle_rad']
    diameter = tip['diameter_m']

    def centre(angle):
        return 2 * math.sqrt(pivot * pivot + arm * arm + 2 * pivot * arm * math.cos(angle))

    lower, upper = centre(closed), centre(opened)
    return {
        'schema_version': 1, 'family': 'three_finger', 'model': model,
        'fingertip_position': int(position), 'fingertip_material': fingertip,
        'mesh': tip['mesh'],
        'device_settings': {
            'finger_length_m': product['finger_length_m'],
            'finger_height_m': product['finger_height_m'],
            'fingertip_position': int(position), 'fingertip_diameter_m': diameter,
        },
        'geometry': {
            'pivot_radius_m': pivot, 'finger_reach_m': arm,
            'mounting_offset_m': (int(position) - 2) * product['mounting_step_m'],
            'visual_angle_offset_rad': offset,
            'native_open_angle_rad': opened, 'native_closed_angle_rad': closed,
            'visual_angle_minimum_rad': offset - closed,
            'visual_angle_maximum_rad': offset - opened,
            'minimum_center_diameter_m': lower,
            'maximum_center_diameter_m': upper,
            'minimum_external_diameter_m': max(0., lower - diameter),
            'maximum_external_diameter_m': upper - diameter,
            'minimum_internal_diameter_m': lower + diameter,
            'maximum_internal_diameter_m': upper + diameter,
        },
    }


def main():
    """Print a resolved stock configuration for inspection or offline tools."""
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True, choices=['3fg15', '3fg25'])
    parser.add_argument('--position', default='auto', choices=['auto', '1', '2', '3'])
    parser.add_argument('--fingertip', default='auto')
    parser.add_argument('--catalog-path', type=Path)
    args = parser.parse_args()
    try:
        result = resolve(args.model, args.position, args.fingertip, catalog_path=args.catalog_path)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    print(yaml.safe_dump(result, sort_keys=False), end='')


if __name__ == '__main__':
    main()
