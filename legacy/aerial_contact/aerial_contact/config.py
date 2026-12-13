# Copyright 2026 Ibraheem Saleem
# SPDX-License-Identifier: Apache-2.0

"""Load and validate the shared SI-unit simulation configuration."""

import math
from pathlib import Path
import re

from aerial_contact.physics import gravity_equilibrium, probe_clearance
import yaml


FIELDS = {
    'world': {'name', 'step_size', 'real_time_factor'},
    'target': {'length', 'width', 'thickness', 'mass', 'stiffness',
               'damping', 'hinge_height'},
    'drone': {'mass', 'rotor_radius', 'rotor_arm', 'rotor_plane_offset',
              'probe_length', 'probe_radius', 'probe_mass'},
    'airflow': {'rho', 'cd', 'radial_spread', 'panels', 'enabled', 'thrust_scale'},
    'experiment': {'standoff', 'duration', 'pulse_start', 'pulse_duration',
                   'pulse_torque', 'log_period', 'standoffs'},
}


def package_share():
    """Locate installed package assets, falling back to this source package."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory('aerial_contact'))
        if (path / 'config' / 'default.yaml').is_file():
            return path
    except (ImportError, LookupError):
        pass
    return Path(__file__).resolve().parents[1]


def load_config(path=None):
    """Load a complete YAML configuration and reject unsafe parameter values."""
    path = Path(path) if path is not None else package_share() / 'config/default.yaml'
    with path.open(encoding='utf-8') as stream:
        cfg = yaml.safe_load(stream)
    validate_config(cfg)
    return cfg


def _number(value, name, zero=False, signed=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{name} must be a finite number')
    if not math.isfinite(value):
        raise ValueError(f'{name} must be finite')
    if not signed and (value < 0 if zero else value <= 0):
        relation = 'nonnegative' if zero else 'positive'
        raise ValueError(f'{name} must be {relation}')


def validate_config(cfg):
    """Validate schema, physical domains, rotor clearance and nominal thrust."""
    if not isinstance(cfg, dict) or set(cfg) != set(FIELDS):
        raise ValueError(f'Configuration requires exactly these groups: {list(FIELDS)}')
    for group, fields in FIELDS.items():
        values = cfg[group]
        if not isinstance(values, dict) or set(values) != fields:
            raise ValueError(f'{group} requires exactly these fields: {sorted(fields)}')
        for key, value in values.items():
            if key in {'name', 'enabled', 'standoffs'}:
                continue
            _number(value, f'{group}.{key}',
                    zero=key in {'damping', 'cd', 'thrust_scale', 'pulse_start',
                                 'real_time_factor'},
                    signed=key == 'pulse_torque')
    if not isinstance(cfg['world']['name'], str) or not re.fullmatch(
            r'[A-Za-z][A-Za-z0-9_]*', cfg['world']['name']):
        raise ValueError('world.name must be a simple SDF identifier')
    a, t, d, e = (cfg[key] for key in ('airflow', 'target', 'drone', 'experiment'))
    if not isinstance(a['enabled'], bool):
        raise ValueError('airflow.enabled must be a boolean')
    if type(a['panels']) is not int or not 1 <= a['panels'] <= 10000:
        raise ValueError('airflow.panels must be an integer from 1 to 10000')
    if not isinstance(e['standoffs'], list) or not e['standoffs']:
        raise ValueError('experiment.standoffs must be a nonempty list')
    if d['rotor_plane_offset'] != 0.06:
        raise ValueError('drone.rotor_plane_offset must be 0.06 for the pinned x500 geometry')
    for distance in [e['standoff'], *e['standoffs']]:
        _number(distance, 'experiment.standoff')
        if distance <= t['length'] * math.sin(0.9) + t['thickness'] / 2:
            raise ValueError('standoff allows the target to cross the rotor plane')
        if distance <= 0.03 + d['probe_length'] - d['rotor_plane_offset']:
            raise ValueError('standoff causes initial contact with the probe')
        if t['hinge_height'] - distance - d['rotor_plane_offset'] <= 0.24:
            raise ValueError('standoff places the drone fixture into the ground')
        at_distance = {**cfg, 'experiment': {**e, 'standoff': distance}}
        if probe_clearance(gravity_equilibrium(cfg), at_distance) <= 0:
            raise ValueError('gravity equilibrium causes probe contact at this standoff')
    if t['mass'] * 9.81 * t['length'] / 2 * math.cos(0.9) >= t['stiffness'] * 0.9:
        raise ValueError('gravity equilibrium is beyond the target joint limit')
    # Pinned PX4 x500: kT=8.54858e-6 N/(rad/s)^2, maximum speed=1000 rad/s.
    if (d['mass'] + d['probe_mass']) * 9.81 * a['thrust_scale'] > 34.19432:
        raise ValueError('requested thrust exceeds the pinned x500 rotor maximum')
    if e['log_period'] < cfg['world']['step_size']:
        raise ValueError('log_period must be at least world.step_size')
