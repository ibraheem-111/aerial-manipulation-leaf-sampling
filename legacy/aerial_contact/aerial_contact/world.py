# Copyright 2026 Ibraheem Saleem
# SPDX-License-Identifier: Apache-2.0

"""Generate the Gazebo bench from shared configuration and pinned x500 assets."""

from copy import deepcopy
import math
from pathlib import Path
import warnings
import xml.etree.ElementTree as ET

from aerial_contact.config import package_share, validate_config
from aerial_contact.physics import box_inertia, GRAVITY


def _element(parent, tag, value=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    if value is not None:
        node.text = str(value).lower() if isinstance(value, bool) else str(value)
    return node


def _pose(parent, x=0, y=0, z=0):
    return _element(parent, 'pose', f'{x} {y} {z} 0 0 0')


def _inertia(link, mass, moments, x=0):
    inertial = _element(link, 'inertial')
    _pose(inertial, x=x)
    _element(inertial, 'mass', mass)
    inertia = _element(inertial, 'inertia')
    for key, value in zip(('ixx', 'iyy', 'izz'), moments):
        _element(inertia, key, value)
    for key in ('ixy', 'ixz', 'iyz'):
        _element(inertia, key, 0)


def _shape(link, shape, dimensions, color, x=0):
    for kind in ('collision', 'visual'):
        item = _element(link, kind, name=f'{link.attrib["name"]}_{kind}')
        _pose(item, x=x)
        geometry = _element(item, 'geometry')
        node = _element(geometry, shape)
        for key, value in dimensions.items():
            _element(node, key, value)
        if kind == 'visual':
            material = _element(item, 'material')
            _element(material, 'ambient', color)
            _element(material, 'diffuse', color)


def _fixture(world, cfg, models_dir):
    t, d, e = (cfg[key] for key in ('target', 'drone', 'experiment'))
    asset = models_dir / 'x500_base/model.sdf'
    if not asset.is_file():
        raise FileNotFoundError(f'Pinned x500 model is missing: {asset}')
    drone = deepcopy(ET.parse(asset).getroot().find('model'))
    drone.set('name', 'drone_fixture')
    drone.find('pose').text = (
        f'{t["length"] / 2} 0 '
        f'{t["hinge_height"] - e["standoff"] - d["rotor_plane_offset"]} 0 0 0')
    drone.find('static').text = 'true'
    # Absolute vendor paths make the generated artifact runnable from any cwd.
    for node in drone.iter():
        if node.text and node.text.startswith('model://x500_base/'):
            node.text = str(models_dir / node.text.removeprefix('model://'))
    probe = _element(drone, 'link', name='probe')
    _pose(probe, z=0.03 + d['probe_length'] / 2)
    mass, radius, length = d['probe_mass'], d['probe_radius'], d['probe_length']
    transverse = mass * (3 * radius**2 + length**2) / 12
    _inertia(probe, mass, (transverse, transverse, mass * radius**2 / 2))
    _shape(probe, 'cylinder', {'radius': radius, 'length': length}, '0.9 0.4 0.1 1')
    joint = _element(drone, 'joint', name='probe_fixed', type='fixed')
    _element(joint, 'parent', 'base_link')
    _element(joint, 'child', 'probe')
    world.append(drone)


def generate_world(cfg, output_path, csv_path, models_dir=None):
    """Write a complete SDF world with actual dynamic hinge and force logging."""
    validate_config(cfg)
    pinned = {'mass': 2.0643076923076924, 'rotor_radius': 0.139615384615,
              'rotor_arm': 0.174}
    changed = [key for key, value in pinned.items()
               if not math.isclose(cfg['drone'][key], value, rel_tol=1e-9)]
    if changed:
        warnings.warn(
            f'Changed analytical drone parameters {changed}; the pinned x500 '
            'fixture meshes, collisions and inertias remain unchanged. These '
            'parameters affect nominal hover thrust or the analytical airflow field.',
            UserWarning, stacklevel=2)
    output_path = Path(output_path).expanduser().resolve()
    csv_path = Path(csv_path).expanduser().resolve()
    models_dir = Path(models_dir) if models_dir else package_share() / 'models'
    models_dir = models_dir.expanduser().resolve()
    t, d, a, e = (cfg[key] for key in ('target', 'drone', 'airflow', 'experiment'))
    root = ET.Element('sdf', {'version': '1.9'})
    world = _element(root, 'world', name=cfg['world']['name'])
    _element(world, 'gravity', f'0 0 {-GRAVITY}')
    physics = _element(world, 'physics', name='physics', type='ignored')
    _element(physics, 'max_step_size', cfg['world']['step_size'])
    _element(physics, 'real_time_factor', cfg['world']['real_time_factor'])
    for filename, name in (
            ('physics', 'Physics'), ('user-commands', 'UserCommands'),
            ('scene-broadcaster', 'SceneBroadcaster')):
        _element(world, 'plugin', filename=f'gz-sim-{filename}-system',
                 name=f'gz::sim::systems::{name}')
    scene = _element(world, 'scene')
    _element(scene, 'ambient', '0.5 0.5 0.5 1')
    _element(scene, 'background', '0.12 0.16 0.22 1')
    light = _element(world, 'light', name='sun', type='directional')
    _pose(light, z=10)
    _element(light, 'diffuse', '0.9 0.9 0.9 1')
    _element(light, 'direction', '-0.5 0.2 -1')
    _element(light, 'cast_shadows', True)
    ground = _element(world, 'model', name='ground')
    _element(ground, 'static', True)
    link = _element(ground, 'link', name='ground_link')
    _shape(link, 'plane', {'normal': '0 0 1', 'size': '8 8'}, '0.3 0.34 0.38 1')

    target = _element(world, 'model', name='compliant_target')
    _pose(target, z=t['hinge_height'])
    _element(target, 'self_collide', False)
    support = _element(target, 'link', name='support')
    _pose(support, x=-0.04)
    _inertia(support, 1., box_inertia(1., 0.08, 0.08, 0.03))
    _shape(support, 'box', {'size': '0.08 0.08 0.03'}, '0.55 0.58 0.62 1')
    fixed = _element(target, 'joint', name='support_fixed', type='fixed')
    _element(fixed, 'parent', 'world')
    _element(fixed, 'child', 'support')
    strip = _element(target, 'link', name='strip')
    _inertia(strip, t['mass'], box_inertia(
        t['mass'], t['length'], t['width'], t['thickness']), x=t['length'] / 2)
    _shape(strip, 'box', {'size': f'{t["length"]} {t["width"]} {t["thickness"]}'},
           '0.25 0.8 0.35 1', x=t['length'] / 2)
    joint = _element(target, 'joint', name='hinge', type='revolute')
    _element(joint, 'parent', 'support')
    _element(joint, 'child', 'strip')
    _pose(joint)
    axis = _element(joint, 'axis')
    _element(axis, 'xyz', '0 1 0')
    limits = _element(axis, 'limit')
    _element(limits, 'lower', -0.9)
    _element(limits, 'upper', 0.9)
    _element(limits, 'effort', 10.)
    _element(limits, 'velocity', 100.)
    dynamics = _element(axis, 'dynamics')
    _element(dynamics, 'damping', t['damping'])
    _element(dynamics, 'spring_stiffness', t['stiffness'])
    _element(dynamics, 'spring_reference', 0.)
    states = _element(target, 'plugin', filename='gz-sim-joint-state-publisher-system',
                      name='gz::sim::systems::JointStatePublisher')
    _element(states, 'joint_name', 'hinge')
    _element(states, 'topic', '/aerial_contact/joint_state')
    plugin = _element(target, 'plugin', filename='libaerial_contact_aero.so',
                      name='aerial_contact::LeafAerodynamics')
    parameters = {
        **{key: t[key] for key in ('length', 'width', 'mass', 'stiffness',
                                   'damping', 'hinge_height')},
        **{key: a[key] for key in ('rho', 'cd', 'radial_spread', 'panels')},
        **{key: d[key] for key in ('rotor_radius', 'rotor_arm')},
        **{key: e[key] for key in ('pulse_start', 'pulse_duration', 'pulse_torque',
                                   'log_period')},
        'rotor_plane_z': t['hinge_height'] - e['standoff'],
        'rotor_center_x': t['length'] / 2, 'rotor_center_y': 0.,
        'thrust_total': (d['mass'] + d['probe_mass']) * GRAVITY * a['thrust_scale'],
        'airflow_enabled': a['enabled'], 'csv_path': str(csv_path),
    }
    for key, value in parameters.items():
        _element(plugin, key, value)
    _fixture(world, cfg, models_dir)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(root, space='  ')
    ET.ElementTree(root).write(output_path, encoding='utf-8', xml_declaration=True)
    return output_path
