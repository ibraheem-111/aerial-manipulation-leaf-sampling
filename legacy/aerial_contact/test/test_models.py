# Copyright 2026 Ibraheem Saleem
# SPDX-License-Identifier: Apache-2.0

"""Independent mechanical checks and generated-world contract checks."""

import copy
import math
import xml.etree.ElementTree as ET

from aerial_contact.config import load_config, validate_config
from aerial_contact.physics import (airflow_torque, box_inertia,
                                    gravity_equilibrium, hinge_inertia,
                                    induced_velocity, probe_clearance,
                                    reference_trace)
from aerial_contact.world import generate_world

import numpy as np

import pytest


def test_rectangular_inertia_and_parallel_axis():
    """Use hand-evaluated cuboid moments, including the hinge offset."""
    assert box_inertia(12., 3., 2., 1.) == (5., 10., 13.)
    cfg = load_config()
    cfg['target'].update(mass=12., length=3., width=2., thickness=1.)
    assert hinge_inertia(cfg) == 37.


def test_disc_velocity_limits_and_thrust_scaling():
    """Check momentum-theory disc speed and upstream asymptotics."""
    radius, thrust, rho = 0.2, 4., 1.25
    disc_speed = math.sqrt(thrust / (2 * rho * math.pi * radius**2))
    assert induced_velocity(0., radius, thrust, rho) == pytest.approx(disc_speed)
    assert induced_velocity(radius, radius, thrust, rho) == pytest.approx(
        disc_speed * (1 - 1 / math.sqrt(2)))
    assert induced_velocity(100., radius, thrust, rho) < disc_speed * 3e-6
    assert induced_velocity(0.5, radius, 4 * thrust, rho) == pytest.approx(
        2 * induced_velocity(0.5, radius, thrust, rho))
    with pytest.raises(ValueError, match='height'):
        induced_velocity(-0.1, radius, thrust, rho)


def test_gravity_equilibrium_has_uncompensated_sag():
    """Compare against the numerical root computed independently offline."""
    cfg = load_config()
    theta = gravity_equilibrium(cfg)
    assert theta == pytest.approx(0.34606538656359676, abs=1e-10)
    assert cfg['target']['stiffness'] * theta == pytest.approx(
        cfg['target']['mass'] * 9.81 * cfg['target']['length'] / 2 * math.cos(theta))


def test_normal_panel_drag_sign_and_motion_damping():
    """A horizontal target feels downward inflow; still air damps motion."""
    cfg = load_config()
    torque, speed = airflow_torque(0., 0., cfg)
    assert torque > 0 and speed > 0
    farther = copy.deepcopy(cfg)
    farther['experiment']['standoff'] = 0.65
    assert airflow_torque(0., 0., farther)[0] < torque
    cfg['airflow']['thrust_scale'] = 0.
    moving_torque, speed = airflow_torque(0., 2., cfg)
    # Integral: -.5*rho*Cd*w*omega^2*L^4/4.
    t, a = cfg['target'], cfg['airflow']
    expected = -0.5 * a['rho'] * a['cd'] * t['width'] * 4 * t['length']**4 / 4
    assert moving_torque == pytest.approx(expected, rel=0.002)
    assert speed == 0.
    cfg['airflow']['enabled'] = False
    assert airflow_torque(0.2, 5., cfg) == (0., 0.)


def test_reference_settles_to_gravity_equilibrium_without_air():
    """The independent integrator retains gravity and damps initial release."""
    cfg = load_config()
    cfg['airflow']['enabled'] = False
    cfg['experiment']['pulse_torque'] = 0.
    trace = reference_trace(cfg, np.array([0., 0.001, 8.]))
    assert trace.shape == (3, 2)
    assert np.array_equal(trace[0], [0., 0.])
    assert trace[1, 0] > 0 and trace[1, 1] > 0
    assert trace[-1, 0] == pytest.approx(gravity_equilibrium(cfg), abs=1e-6)
    assert abs(trace[-1, 1]) < 1e-6


@pytest.mark.parametrize('group,key,value', [
    ('target', 'mass', -1.), ('airflow', 'rho', float('nan')),
    ('airflow', 'panels', 2.5), ('experiment', 'standoff', 0.05),
    ('experiment', 'standoff', 1.25),
    ('experiment', 'standoff', 0.13), ('drone', 'rotor_plane_offset', 0.07),
    ('target', 'stiffness', 0.0001), ('airflow', 'thrust_scale', 2.),
    ('world', 'step_size', 0.), ('drone', 'rotor_raduis', 0.1),
])
def test_invalid_parameters_are_rejected(group, key, value):
    """Reject impossible physics, invalid discretization and spelling errors."""
    cfg = load_config()
    cfg[group][key] = value
    with pytest.raises(ValueError):
        validate_config(cfg)


def test_generated_world_mechanics_and_plugin_contract(tmp_path):
    """Verify actual x500 asset import and force-system parameter wiring."""
    cfg = load_config()
    output = generate_world(cfg, tmp_path / 'world.sdf', tmp_path / 'data.csv')
    root = ET.parse(output).getroot()
    target = root.find("world/model[@name='compliant_target']")
    joint = target.find("joint[@name='hinge']")
    assert joint.findtext('axis/xyz') == '0 1 0'
    assert float(joint.findtext('axis/dynamics/spring_reference')) == 0.
    assert float(joint.findtext('axis/dynamics/spring_stiffness')) == 0.02
    assert float(joint.findtext('axis/limit/lower')) == -0.9
    assert float(joint.findtext('axis/limit/upper')) == 0.9
    assert joint.findtext('child') == 'strip'
    assert target.find("joint[@name='support_fixed']/parent").text == 'world'
    plugin = target.find("plugin[@name='aerial_contact::LeafAerodynamics']")
    assert plugin.findtext('csv_path') == str(tmp_path / 'data.csv')
    assert float(plugin.findtext('rotor_plane_z')) == pytest.approx(1.2)
    assert float(plugin.findtext('thrust_total')) == pytest.approx(
        (cfg['drone']['mass'] + cfg['drone']['probe_mass']) * 9.81)
    assert target.find("plugin[@name='gz::sim::systems::JointStatePublisher']"
                       '/topic').text == '/aerial_contact/joint_state'
    drone = root.find("world/model[@name='drone_fixture']")
    assert drone.findtext('static') == 'true'
    assert drone.find("link[@name='base_link']/visual") is not None
    assert drone.find("link[@name='probe']/collision/geometry/cylinder") is not None


def test_reference_rejects_stop_impacts_and_out_of_domain_inflow():
    """Refuse analytical predictions outside the contact-free hinge model."""
    cfg = load_config()
    cfg['airflow']['enabled'] = False
    cfg['experiment'].update(pulse_start=0., pulse_torque=0.2)
    with pytest.raises(ValueError, match='joint limit'):
        reference_trace(cfg, [0., 0.1])
    cfg['airflow']['enabled'] = True
    cfg['experiment']['standoff'] = 0.01
    with pytest.raises(ValueError, match='rotor plane'):
        airflow_torque(0.9, 0., cfg)


def test_unbounded_batch_speed_is_valid():
    """Allow Gazebo's zero real-time factor for unbounded batch execution."""
    cfg = load_config()
    cfg['world']['real_time_factor'] = 0.
    validate_config(cfg)


@pytest.mark.parametrize('parameter,value', [
    ('mass', 2.1), ('rotor_arm', 0.18), ('rotor_radius', 0.15),
])
def test_changed_analytical_drone_parameters_warn(tmp_path, parameter, value):
    """Tell users when analytical changes diverge from the pinned fixture."""
    cfg = load_config()
    cfg['drone'][parameter] = value
    with pytest.warns(UserWarning, match='pinned x500'):
        generate_world(cfg, tmp_path / 'world.sdf', tmp_path / 'data.csv')


def test_probe_clearance_accounts_for_radius_tilt_and_thickness():
    """Check hand-calculated lower-face separation above the cylinder top."""
    cfg = load_config()
    assert probe_clearance(0., cfg) == pytest.approx(0.1795)
    assert probe_clearance(math.pi / 6, cfg) == pytest.approx(
        0.18 - 0.079 / math.sqrt(3) - 0.001 / math.sqrt(3))
    cfg['experiment']['standoff'] = 0.13
    assert probe_clearance(gravity_equilibrium(cfg), cfg) < 0
    # A nearly vertical strip no longer projects over the cylinder.
    assert probe_clearance(1.2, cfg) == math.inf


def test_reference_rejects_transient_probe_contact():
    """Catch release overshoot even when passive equilibrium has clearance."""
    cfg = load_config()
    cfg['experiment']['standoff'] = 0.16
    cfg['airflow']['enabled'] = False
    validate_config(cfg)
    assert probe_clearance(gravity_equilibrium(cfg), cfg) > 0
    with pytest.raises(ValueError, match='probe contact'):
        reference_trace(cfg, [0., 0.5])


def test_default_nearest_standoff_trace_remains_contact_free():
    """Keep the accepted nearest sweep distance despite worst-angle overlap."""
    cfg = load_config()
    cfg['experiment']['standoff'] = 0.2
    validate_config(cfg)
    assert probe_clearance(0.9, cfg) < 0
    trace = reference_trace(cfg, np.linspace(0., 8., 81))
    assert min(probe_clearance(theta, cfg) for theta in trace[:, 0]) > 0
