# Copyright 2026 Ibraheem Saleem
# SPDX-License-Identifier: Apache-2.0
"""Validate experiment data handling independently of Gazebo launch."""

import importlib.util

import pytest


def implementation():
    """Require the real experiment implementation before exercising it."""
    spec = importlib.util.find_spec('aerial_contact.experiments')
    assert spec is not None, 'Experiment validation module is missing'
    from aerial_contact import experiments
    return experiments


def test_csv_rejects_nonfinite_physics(tmp_path):
    """A crashed/unstable trace must never become a successful result."""
    module = implementation()
    path = tmp_path / 'trace.csv'
    path.write_text('time_s,theta_rad,omega_rad_s,aero_torque_nm,'
                    'pulse_torque_nm,air_speed_m_s,standoff_m\n'
                    '0,0,0,0,0,0,0.3\n'
                    '1,nan,0,0,0,0,0.3\n')
    with pytest.raises(ValueError, match='finite'):
        module.read_trace(path)


def test_csv_rejects_stalled_clock(tmp_path):
    """Repeated simulation timestamps must be rejected."""
    module = implementation()
    path = tmp_path / 'trace.csv'
    path.write_text('time_s,theta_rad,omega_rad_s,aero_torque_nm,'
                    'pulse_torque_nm,air_speed_m_s,standoff_m\n'
                    '0,0,0,0,0,0,0.3\n'
                    '0,0.1,0,0,0,0,0.3\n')
    with pytest.raises(ValueError, match='increasing'):
        module.read_trace(path)


def test_summary_uses_final_window_and_preserves_units(tmp_path):
    """Initial transients must not be counted as steady deflection."""
    module = implementation()
    path = tmp_path / 'trace.csv'
    path.write_text('time_s,theta_rad,omega_rad_s,aero_torque_nm,'
                    'pulse_torque_nm,air_speed_m_s,standoff_m\n'
                    '0,0,0,0,0,0,0.3\n'
                    '1,0.3,0.01,0.001,0,1,0.3\n'
                    '2,0.4,0,0.002,0,2,0.3\n'
                    '3,0.4,0,0.002,0,2,0.3\n')
    result = module.trace_summary(module.read_trace(path), final_window=1.0)
    assert result['steady_theta_rad'] == pytest.approx(0.4)
    assert result['steady_aero_torque_nm'] == pytest.approx(0.002)
    assert result['samples'] == 4


def test_output_directory_does_not_overwrite_prior_results(tmp_path):
    """Reruns must not silently destroy recorded evidence."""
    module = implementation()
    path = tmp_path / 'run'
    path.mkdir()
    marker = path / 'summary.json'
    marker.write_text('{"original": true}')
    with pytest.raises(FileExistsError):
        module.prepare_output(path)
    assert marker.read_text() == '{"original": true}'


def test_airflow_configuration_is_respected():
    """The default experiment must not silently override an airflow-off config."""
    module = implementation()
    from aerial_contact.config import load_config
    cfg = load_config()
    cfg['airflow']['enabled'] = False
    assert hasattr(module, 'experiment_config'), 'Explicit mode configuration is missing'
    actual = module.experiment_config(cfg, 'airflow', False)
    assert actual['airflow']['enabled'] is False
    assert cfg['world']['real_time_factor'] == 1.0
    assert actual['world']['real_time_factor'] == 0.0
