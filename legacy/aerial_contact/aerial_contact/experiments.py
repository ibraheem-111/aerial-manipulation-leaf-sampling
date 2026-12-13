# Copyright 2026 Ibraheem Saleem
# SPDX-License-Identifier: Apache-2.0
"""Run owned Gazebo processes and preserve evidence from the physical bench."""

import copy
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import signal
import subprocess
import sys
import uuid

import numpy as np
import yaml


COLUMNS = ('time_s', 'theta_rad', 'omega_rad_s', 'aero_torque_nm',
           'pulse_torque_nm', 'air_speed_m_s', 'standoff_m')


def prepare_output(path=None):
    """Create a fresh result directory without overwriting previous evidence."""
    if path is None:
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
        path = Path.cwd() / 'runs' / 'aerial_contact' / stamp
    output = Path(path).expanduser().resolve()
    if output.exists() and any(output.iterdir()):
        raise FileExistsError(f'Result directory is not empty: {output}')
    output.mkdir(parents=True, exist_ok=True)
    (output / 'COLCON_IGNORE').touch()
    return output


def read_trace(path):
    """Reject missing, nonfinite, malformed, or nonmonotonic simulator data."""
    data = np.genfromtxt(path, delimiter=',', names=True, dtype=float)
    data = np.atleast_1d(data)
    if data.dtype.names != COLUMNS or len(data) < 2:
        raise ValueError('Trace requires the documented CSV columns and at least two samples')
    if any(not np.all(np.isfinite(data[name])) for name in COLUMNS):
        raise ValueError('Trace values must all be finite')
    if not np.all(np.diff(data['time_s']) > 0):
        raise ValueError('Simulation time must be strictly increasing')
    return data


def trace_summary(data, final_window=1.0):
    """Summarize the final simulation-time window in explicit SI units."""
    tail = data[data['time_s'] >= data['time_s'][-1] - final_window]
    return {
        'samples': len(data),
        'last_time_s': float(data['time_s'][-1]),
        'steady_theta_rad': float(np.mean(tail['theta_rad'])),
        'steady_theta_deg': float(np.rad2deg(np.mean(tail['theta_rad']))),
        'steady_theta_std_rad': float(np.std(tail['theta_rad'])),
        'steady_omega_rms_rad_s': float(np.sqrt(np.mean(tail['omega_rad_s'] ** 2))),
        'steady_aero_torque_nm': float(np.mean(tail['aero_torque_nm'])),
        'steady_air_speed_m_s': float(np.mean(tail['air_speed_m_s'])),
        'standoff_m': float(tail['standoff_m'][-1]),
    }


def gazebo_environment():
    """Resolve installed assets and isolate this simulation's transport traffic."""
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    models = Path(get_package_share_directory('aerial_contact')) / 'models'
    plugin = Path(get_package_prefix('aerial_contact_gazebo')) / 'lib'
    environment = os.environ.copy()
    environment.setdefault('GZ_PARTITION', 'aerial_contact_' + uuid.uuid4().hex)
    environment['GZ_SIM_RESOURCE_PATH'] = str(models) + os.pathsep + environment.get(
        'GZ_SIM_RESOURCE_PATH', '')
    environment['GZ_SIM_SYSTEM_PLUGIN_PATH'] = str(plugin) + os.pathsep + environment.get(
        'GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    return environment, models


def stop_process(process):
    """Stop only the process group created by this experiment."""
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def plot_trace(data, reference, output):
    """Export readable angle and torque plots with distinct evidence labels."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True, layout='constrained')
    axes[0].plot(data['time_s'], np.rad2deg(data['theta_rad']), label='Gazebo joint observation')
    if reference is not None:
        axes[0].plot(data['time_s'], np.rad2deg(reference[:, 0]), '--',
                     label='Independent ODE reference', linewidth=1)
    axes[0].set_ylabel('Downward hinge angle [deg]')
    axes[0].legend()
    axes[0].set_title('Prescribed x500 pose / dynamic target — synthetic simulation')
    axes[1].plot(data['time_s'], data['aero_torque_nm'], label='Applied aerodynamic torque')
    axes[1].plot(data['time_s'], data['pulse_torque_nm'], label='Applied excitation torque')
    axes[1].set_ylabel('Torque [N m]')
    axes[1].set_xlabel('Simulation time [s]')
    axes[1].legend()
    for axis in axes:
        axis.grid(alpha=0.25)
    fig.savefig(Path(output) / 'trace.png', dpi=160)
    fig.savefig(Path(output) / 'trace.svg')
    plt.close(fig)


def experiment_config(config, mode, interactive):
    """Apply explicit experiment controls while honoring an airflow-off setting."""
    from aerial_contact.config import validate_config
    cfg = copy.deepcopy(config)
    if mode not in ('airflow', 'control', 'ringdown'):
        raise ValueError(f'Unknown experiment mode: {mode}')
    if mode != 'airflow':
        cfg['airflow']['enabled'] = False
    if mode != 'ringdown':
        cfg['experiment']['pulse_torque'] = 0.0
    if not interactive:
        cfg['world']['real_time_factor'] = 0.0
    validate_config(cfg)
    return cfg


def run_experiment(config, output=None, mode='airflow', interactive=False):
    """Run a bounded experiment, or an interactive scene until it is closed."""
    from aerial_contact.physics import gravity_equilibrium, probe_clearance, reference_trace
    from aerial_contact.world import generate_world
    cfg = experiment_config(config, mode, interactive)
    folder = prepare_output(output)
    environment, models = gazebo_environment()
    (folder / 'config.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
    world = generate_world(cfg, folder / 'world.sdf', folder / 'trace.csv', models)
    command = ['gz', 'sim', '-r', '-v', '2']
    if interactive:
        command += ['--gui-config', str(models.parent / 'config/bench_gui.config')]
    if not interactive:
        steps = math.ceil(cfg['experiment']['duration'] / cfg['world']['step_size'])
        command += ['-s', '--iterations', str(steps)]
    command += [str(world)]
    metadata = {'mode': mode, 'vehicle_mode': 'prescribed_pose_fixture',
                'started_utc': datetime.now(timezone.utc).isoformat(),
                'python': sys.executable, 'platform': platform.platform(),
                'command': command, 'partition': environment['GZ_PARTITION'],
                'interactive': interactive,
                'gazebo_version': subprocess.check_output(
                    ['gz', 'sim', '--versions'], env=environment, text=True).strip(),
                'ros_distro': environment.get('ROS_DISTRO'),
                'python_source_sha256': {
                    path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                    for path in Path(__file__).resolve().parent.glob('*.py')}}
    (folder / 'model_provenance.json').write_bytes((models / 'provenance.json').read_bytes())
    (folder / 'run.json').write_text(json.dumps(metadata, indent=2) + '\n')
    print(f'{mode}: {folder}', flush=True)
    process = None
    try:
        with (folder / 'gazebo.log').open('w') as log:
            process = subprocess.Popen(command, env=environment, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            try:
                timeout = None if interactive else max(45.0, cfg['experiment']['duration'] * 5)
                code = process.wait(timeout=timeout)
            except KeyboardInterrupt:
                stop_process(process)
                code = process.returncode
            if code not in (0, -signal.SIGINT, 130):
                raise RuntimeError(f'Gazebo exited {code}; inspect {folder / "gazebo.log"}')
        data = read_trace(folder / 'trace.csv')
        if not interactive:
            tolerance = 2 * max(cfg['experiment']['log_period'], cfg['world']['step_size'])
            if data['time_s'][-1] < cfg['experiment']['duration'] - tolerance:
                raise RuntimeError('Gazebo stopped before the requested simulation duration')
        summary = trace_summary(data)
        clearance = min(probe_clearance(theta, cfg) for theta in data['theta_rad'])
        if clearance <= 0:
            raise ValueError('Observed leaf reached the probe; contact-free reference is invalid')
        summary.update({'mode': mode, 'vehicle_mode': 'prescribed_pose_fixture',
                        'airflow_enabled': cfg['airflow']['enabled'],
                        'min_probe_clearance_m': clearance if math.isfinite(clearance) else None,
                        'gravity_equilibrium_rad': gravity_equilibrium(cfg),
                        'evidence': 'Gazebo joint observations; uncalibrated synthetic airflow'})
        reference = None
        if not interactive:
            reference = reference_trace(cfg, data['time_s'])
            errors = data['theta_rad'] - reference[:, 0]
            summary['reference_rmse_rad'] = float(np.sqrt(np.mean(errors ** 2)))
            summary['reference_max_error_rad'] = float(np.max(np.abs(errors)))
            np.savetxt(folder / 'reference.csv',
                       np.column_stack([data['time_s'], reference]), delimiter=',',
                       header='time_s,theta_rad,omega_rad_s', comments='')
        plot_trace(data, reference, folder)
        (folder / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        return folder, summary
    except BaseException as error:
        (folder / 'failure.json').write_text(json.dumps(
            {'error': str(error), 'type': type(error).__name__}, indent=2) + '\n')
        raise
    finally:
        if process is not None:
            stop_process(process)


def run_sweep(config, output=None):
    """Measure standoff response relative to an observed airflow-off control."""
    root = prepare_output(output)
    cfg = copy.deepcopy(config)
    _, control = run_experiment(cfg, root / 'control', mode='control')
    summaries = []
    for index, distance in enumerate(cfg['experiment']['standoffs']):
        cfg['experiment']['standoff'] = distance
        _, summary = run_experiment(cfg, root / f'standoff_{index:02d}', mode='airflow')
        summary['delta_theta_deg'] = summary['steady_theta_deg'] - control['steady_theta_deg']
        summaries.append(summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axis = plt.subplots(figsize=(9, 5), layout='constrained')
    axis.plot([s['standoff_m'] for s in summaries],
              [s['delta_theta_deg'] for s in summaries], 'o-',
              label='Gazebo angle minus airflow-off control')
    axis.set(xlabel='Hinge-to-rotor-plane distance [m]',
             ylabel='Additional downward deflection [deg]',
             title='Synthetic inflow / prescribed x500 pose / default target')
    axis.grid(alpha=0.25)
    axis.legend()
    fig.savefig(root / 'standoff.png', dpi=160)
    fig.savefig(root / 'standoff.svg')
    plt.close(fig)
    report = {'control': control, 'standoffs': summaries}
    (root / 'sweep.json').write_text(json.dumps(report, indent=2) + '\n')
    return root, report


def run_validation(config, output=None):
    """Check real Gazebo against ODE, time refinement, and panel refinement."""
    root = prepare_output(output)
    cfg = copy.deepcopy(config)
    coarse_dir, coarse = run_experiment(cfg, root / 'ringdown', mode='ringdown')
    cfg['world']['step_size'] *= 0.5
    fine_dir, fine = run_experiment(cfg, root / 'ringdown_half_step', mode='ringdown')
    coarse_trace = read_trace(coarse_dir / 'trace.csv')
    fine_trace = read_trace(fine_dir / 'trace.csv')
    aligned = np.interp(coarse_trace['time_s'], fine_trace['time_s'], fine_trace['theta_rad'])
    timestep_difference = float(np.max(np.abs(aligned - coarse_trace['theta_rad'])))
    sweep_dir, sweep = run_sweep(config, root / 'sweep')
    cfg = copy.deepcopy(config)
    cfg['airflow']['panels'] *= 2
    cfg['experiment']['standoff'] = config['experiment']['standoffs'][0]
    _, refined = run_experiment(cfg, root / 'double_panels', mode='airflow')
    first = sweep['standoffs'][0]
    panel_difference = abs(first['steady_theta_rad'] - refined['steady_theta_rad'])
    control = sweep['control']
    checks = {
        'ringdown_reference_rmse_below_0.01_rad': coarse['reference_rmse_rad'] < 0.01,
        'half_step_reference_rmse_below_0.01_rad': fine['reference_rmse_rad'] < 0.01,
        'timestep_change_below_0.01_rad': timestep_difference < 0.01,
        'control_equilibrium_error_below_0.001_rad': abs(
            control['steady_theta_rad'] - control['gravity_equilibrium_rad']) < 0.001,
        'control_aero_torque_is_zero': control['steady_aero_torque_nm'] == 0.0,
        'panel_refinement_change_below_0.001_rad': panel_difference < 0.001,
        'all_sweep_traces_near_steady_state': all(
            s['steady_theta_std_rad'] < 0.001 for s in sweep['standoffs']),
        'positive_additional_deflection': (
            all(s['delta_theta_deg'] > 0 for s in sweep['standoffs'])
            if config['airflow']['enabled'] else None),
    }
    report = {'passed': all(v for v in checks.values() if v is not None), 'checks': checks,
              'timestep_max_difference_rad': timestep_difference,
              'panel_steady_difference_rad': panel_difference,
              'ringdown': coarse, 'half_step': fine, 'sweep': str(sweep_dir),
              'limits': 'Numerical/model consistency only; no hardware or PX4 flight validation.'}
    (root / 'validation.json').write_text(json.dumps(report, indent=2) + '\n')
    return root, report
