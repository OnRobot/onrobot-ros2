"""Small SI geometry, mass aggregation and strict YAML helpers for vacuum descriptions."""
import math
import re

import yaml


def _finite(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{label} must be a finite number')
    return float(value)


def _vector(value, label):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f'{label} must have three numbers')
    return [_finite(v, label) for v in value]


def rotation(rpy):
    """Return the URDF fixed-axis roll, pitch, yaw rotation matrix."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]


def _mv(matrix, vector):
    return [sum(matrix[i][j]*vector[j] for j in range(3)) for i in range(3)]


def _add(a, b):
    return [x+y for x,y in zip(a,b)]


def _keys(value, allowed, required, label):
    if not isinstance(value, dict):
        raise ValueError(f'{label} must be a mapping')
    unknown, missing = set(value)-set(allowed), set(required)-set(value)
    if unknown or missing:
        raise ValueError(f'{label}: unknown fields {sorted(unknown)}; missing fields {sorted(missing)}')


class _LayoutLoader(yaml.SafeLoader):
    """Reject duplicate keys instead of silently selecting the last value."""

    def construct_mapping(self, node, deep=False):
        result = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            if not isinstance(key, str) or key in result:
                raise ValueError('custom layout keys must be unique strings')
            result[key] = self.construct_object(value_node, deep=deep)
        return result


def _aggregate(instances):
    mass = sum(p['mass_kg'] for p in instances)
    centers = [_add(p['xyz_m'], _mv(rotation(p['rpy_rad']), p['center_m'])) for p in instances]
    center = [sum(p['mass_kg']*c[i] for p,c in zip(instances,centers))/mass for i in range(3)]
    inertia = [[0.0]*3 for _ in range(3)]
    for part, c in zip(instances, centers):
        m, R, unit = part['mass_kg'], rotation(part['rpy_rad']), part['unit_inertia_m2']
        d = [v-w for v,w in zip(c,center)]
        for i in range(3):
            for j in range(3):
                rotated = sum(R[i][k]*unit[k][l]*R[j][l] for k in range(3) for l in range(3))
                inertia[i][j] += m*(rotated + (sum(v*v for v in d) if i == j else 0) - d[i]*d[j])
    return {'mass_kg': mass, 'center_m': center, 'inertia_kg_m2': inertia}


def validate_frame_names(prefix='', namespace='', parent=''):
    """Validate explicit frame and ROS namespace names before starting nodes."""
    token = r'[A-Za-z_][A-Za-z0-9_]*'
    if not isinstance(prefix, str) or (prefix and not re.fullmatch(token + r'(?:/' + token + r')*/?', prefix)):
        raise ValueError('prefix must contain frame-name segments separated by single slashes')
    if not isinstance(namespace, str) or (namespace not in ('', '/') and not re.fullmatch(r'/?' + token + r'(?:/' + token + r')*', namespace)):
        raise ValueError('namespace must contain ROS name segments separated by single slashes')
    if not isinstance(parent, str) or (parent and not re.fullmatch(token + r'(?:/' + token + r')*', parent)):
        raise ValueError('parent must be a valid frame name without a leading slash')
