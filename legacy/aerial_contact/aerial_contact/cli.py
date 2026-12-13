# Copyright 2026 Ibraheem Saleem
# SPDX-License-Identifier: Apache-2.0
"""Command-line entry points for the explainable Gazebo bench."""

import argparse
import json
from pathlib import Path
import sys

from aerial_contact.config import load_config, validate_config


def main(argv=None):
    """Generate, inspect, run, or validate an explicitly configured scene."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('describe', 'run', 'view', 'sweep', 'validate'))
    parser.add_argument('--config', type=Path, help='Editable YAML; defaults to packaged config')
    parser.add_argument('--output', type=Path,
                        help='Fresh output folder; default: runs/aerial_contact/time')
    parser.add_argument('--mode', choices=('airflow', 'control', 'ringdown'), default='airflow')
    parser.add_argument('--standoff', type=float, help='Hinge height minus rotor-plane height [m]')
    parser.add_argument('--duration', type=float, help='Simulated seconds for bounded experiments')
    args = parser.parse_args(argv)
    try:
        cfg = load_config(args.config)
        if args.standoff is not None:
            cfg['experiment']['standoff'] = args.standoff
        if args.duration is not None:
            cfg['experiment']['duration'] = args.duration
        validate_config(cfg)
        if args.action == 'describe':
            from aerial_contact.physics import gravity_equilibrium, hinge_inertia
            report = {'configuration': cfg,
                      'hinge_inertia_kg_m2': hinge_inertia(cfg),
                      'gravity_equilibrium_rad': gravity_equilibrium(cfg),
                      'vehicle_mode': 'prescribed_pose_fixture',
                      'assumptions': 'Uniform rigid strip and compliant hinge; synthetic inflow.'}
            print(json.dumps(report, indent=2))
            return 0
        from aerial_contact.experiments import run_experiment, run_sweep, run_validation
        if args.action == 'sweep':
            folder, report = run_sweep(cfg, args.output)
        elif args.action == 'validate':
            folder, report = run_validation(cfg, args.output)
        else:
            folder, report = run_experiment(cfg, args.output, args.mode, args.action == 'view')
        print(json.dumps({'output': str(folder), 'result': report}, indent=2))
        return 1 if report.get('passed') is False else 0
    except Exception as error:
        print(f'Experiment failed: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
