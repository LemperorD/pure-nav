#!/usr/bin/env python3
"""Run reproducible planner/controller matrices and parameter sweeps."""

import argparse
import csv
import json
import os
import shutil
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[2]
SIM = ROOT / 'bin/pure_nav_sim_navigation'
CONFIG = ROOT / 'config/simulation.yaml'
PLANNER_ROOT = ROOT / 'src/navigation/nav_common/planner/backends'
CONTROLLER_ROOT = ROOT / 'src/navigation/nav_common/controller/backends'
PLANNERS = ('grid_esdf_ego', 'grid_esdf_minco', 'grid_esdf_minco_opt',
            'grid_esdf_mppi', 'astar', 'astar_bspline', 'jps', 'jps_bspline')
CONTROLLERS = ('mpc', 'omni_pid')
SCENARIOS = {
    'short': ((-3.5, 1.7), 30.0),
    'medium': ((-3.9, -2.1), 45.0),
}


@dataclass
class Spec:
    label: str
    planner: str
    controller: str
    scenario: str = 'short'
    planner_params: dict = field(default_factory=dict)
    controller_params: dict = field(default_factory=dict)
    record: bool = False
    mode: str = 'matrix'


def matrix_specs():
    return [Spec(f'matrix__{planner}__{controller}', planner, controller)
            for planner in PLANNERS for controller in CONTROLLERS]


def tune_specs():
    specs = [
        Spec('tune__ego_mpc_base', 'grid_esdf_ego', 'mpc', mode='tune'),
        Spec('tune__ego_mpc_speed_0.3', 'grid_esdf_ego', 'mpc',
             planner_params={'cruise_speed_mps': 0.3}, mode='tune'),
        Spec('tune__ego_mpc_speed_0.7', 'grid_esdf_ego', 'mpc',
             planner_params={'cruise_speed_mps': 0.7}, mode='tune'),
        Spec('tune__ego_mpc_smooth_200', 'grid_esdf_ego', 'mpc',
             planner_params={'smoothing_samples': 200}, mode='tune'),
        Spec('tune__ego_mpc_lookahead_0.2', 'grid_esdf_ego', 'mpc',
             controller_params={'lookahead_m': 0.2}, mode='tune'),
        Spec('tune__ego_mpc_lookahead_0.5', 'grid_esdf_ego', 'mpc',
             controller_params={'lookahead_m': 0.5}, mode='tune'),
        Spec('tune__ego_pid_base', 'grid_esdf_ego', 'omni_pid', mode='tune'),
        Spec('tune__ego_pid_kp_0.5', 'grid_esdf_ego', 'omni_pid',
             controller_params={'translation_kp': 0.5}, mode='tune'),
        Spec('tune__ego_pid_kp_1.5', 'grid_esdf_ego', 'omni_pid',
             controller_params={'translation_kp': 1.5}, mode='tune'),
        Spec('tune__ego_pid_lookahead_0.5', 'grid_esdf_ego', 'omni_pid',
             controller_params={'lookahead_m': 0.5}, mode='tune'),
        Spec('tune__minco_opt_base', 'grid_esdf_minco_opt', 'mpc', mode='tune'),
        Spec('tune__minco_opt_accel_1.0', 'grid_esdf_minco_opt', 'mpc',
             planner_params={'max_acceleration_mps2': 1.0}, mode='tune'),
        Spec('tune__minco_opt_accel_3.0', 'grid_esdf_minco_opt', 'mpc',
             planner_params={'max_acceleration_mps2': 3.0}, mode='tune'),
        Spec('tune__minco_opt_obstacle_50', 'grid_esdf_minco_opt', 'mpc',
             planner_params={'obstacle_weight': 50.0}, mode='tune'),
        Spec('tune__minco_opt_obstacle_200', 'grid_esdf_minco_opt', 'mpc',
             planner_params={'obstacle_weight': 200.0}, mode='tune'),
        Spec('tune__minco_opt_iter_200_100', 'grid_esdf_minco_opt', 'mpc',
             planner_params={'shape_iterations': 200,
                             'refine_iterations': 100}, mode='tune'),
        Spec('tune__mppi_base', 'grid_esdf_mppi', 'mpc', mode='tune'),
        Spec('tune__mppi_samples_513', 'grid_esdf_mppi', 'mpc',
             planner_params={'mppi_samples': 513}, mode='tune'),
        Spec('tune__mppi_iterations_4', 'grid_esdf_mppi', 'mpc',
             planner_params={'mppi_iterations': 4}, mode='tune'),
        Spec('tune__mppi_temperature_0.15', 'grid_esdf_mppi', 'mpc',
             planner_params={'mppi_temperature': 0.15}, mode='tune'),
        Spec('tune__mppi_noise_0.2', 'grid_esdf_mppi', 'mpc',
             planner_params={'mppi_noise_std_mps': 0.2}, mode='tune'),
    ]
    return specs


def combination_specs():
    return [
        Spec('combine__ego_mpc_speed_0.8', 'grid_esdf_ego', 'mpc',
             planner_params={'cruise_speed_mps': 0.8}, mode='combine'),
        Spec('combine__ego_mpc_speed_1.0', 'grid_esdf_ego', 'mpc',
             planner_params={'cruise_speed_mps': 1.0}, mode='combine'),
        Spec('combine__ego_pid_kp_2.0', 'grid_esdf_ego', 'omni_pid',
             controller_params={'translation_kp': 2.0}, mode='combine'),
        Spec('combine__ego_pid_kp_3.0', 'grid_esdf_ego', 'omni_pid',
             controller_params={'translation_kp': 3.0}, mode='combine'),
        Spec('combine__ego_pid_kp_1.5_look_0.5', 'grid_esdf_ego', 'omni_pid',
             controller_params={'translation_kp': 1.5,
                                'lookahead_m': 0.5}, mode='combine'),
        Spec('combine__minco_opt_accel_3_obstacle_200',
             'grid_esdf_minco_opt', 'mpc',
             planner_params={'max_acceleration_mps2': 3.0,
                             'obstacle_weight': 200.0}, mode='combine'),
        Spec('combine__mppi_temperature_0.1', 'grid_esdf_mppi', 'mpc',
             planner_params={'mppi_temperature': 0.1}, mode='combine'),
        Spec('combine__mppi_temp_0.15_samples_513', 'grid_esdf_mppi', 'mpc',
             planner_params={'mppi_temperature': 0.15,
                             'mppi_samples': 513}, mode='combine'),
        Spec('combine__mppi_temp_0.15_iter_4', 'grid_esdf_mppi', 'mpc',
             planner_params={'mppi_temperature': 0.15,
                             'mppi_iterations': 4}, mode='combine'),
        Spec('combine__mppi_temp_0.15_samples_513_iter_4',
             'grid_esdf_mppi', 'mpc',
             planner_params={'mppi_temperature': 0.15,
                             'mppi_samples': 513,
                             'mppi_iterations': 4}, mode='combine'),
    ]


def validation_specs():
    return [
        Spec('validate__ego_mpc_base', 'grid_esdf_ego', 'mpc',
             scenario='medium', record=True, mode='validate'),
        Spec('validate__ego_mpc_tuned', 'grid_esdf_ego', 'mpc',
             scenario='medium', planner_params={'cruise_speed_mps': 0.7},
             record=True, mode='validate'),
        Spec('validate__ego_pid_base', 'grid_esdf_ego', 'omni_pid',
             scenario='medium', mode='validate'),
        Spec('validate__ego_pid_tuned', 'grid_esdf_ego', 'omni_pid',
             scenario='medium', controller_params={'translation_kp': 1.5,
                                                   'lookahead_m': 0.5},
             record=True, mode='validate'),
        Spec('validate__minco_opt_base', 'grid_esdf_minco_opt', 'mpc',
             scenario='medium', mode='validate'),
        Spec('validate__minco_opt_tuned', 'grid_esdf_minco_opt', 'mpc',
             scenario='medium',
             planner_params={'max_acceleration_mps2': 3.0},
             record=True, mode='validate'),
        Spec('validate__mppi_base', 'grid_esdf_mppi', 'mpc',
             scenario='medium', mode='validate'),
        Spec('validate__mppi_tuned', 'grid_esdf_mppi', 'mpc',
             scenario='medium',
             planner_params={'mppi_temperature': 0.15, 'mppi_samples': 513,
                             'mppi_iterations': 4},
             record=True, mode='validate'),
        Spec('validate__astar_mpc', 'astar', 'mpc',
             scenario='medium', mode='validate'),
        Spec('validate__jps_mpc', 'jps', 'mpc',
             scenario='medium', mode='validate'),
    ]


def validation_tune_specs():
    return [
        Spec('validate_tune__minco_opt_accel_1.0', 'grid_esdf_minco_opt', 'mpc',
             scenario='medium',
             planner_params={'max_acceleration_mps2': 1.0},
             mode='validate_tune'),
        Spec('validate_tune__minco_opt_obstacle_200', 'grid_esdf_minco_opt', 'mpc',
             scenario='medium', planner_params={'obstacle_weight': 200.0},
             mode='validate_tune'),
        Spec('validate_tune__minco_opt_accel_1.0_obstacle_200',
             'grid_esdf_minco_opt', 'mpc', scenario='medium',
             planner_params={'max_acceleration_mps2': 1.0,
                             'obstacle_weight': 200.0},
             mode='validate_tune'),
        Spec('validate_tune__mppi_temperature_0.15', 'grid_esdf_mppi', 'mpc',
             scenario='medium', planner_params={'mppi_temperature': 0.15},
             mode='validate_tune'),
        Spec('validate_tune__mppi_samples_513', 'grid_esdf_mppi', 'mpc',
             scenario='medium', planner_params={'mppi_samples': 513},
             mode='validate_tune'),
    ]


def extra_specs():
    return [
        Spec('extra__ego_mpc_speed_0.8', 'grid_esdf_ego', 'mpc',
             scenario='medium', planner_params={'cruise_speed_mps': 0.8},
             mode='extra'),
        Spec('extra__mppi_samples_1025_short', 'grid_esdf_mppi', 'mpc',
             scenario='short', planner_params={'mppi_samples': 1025},
             mode='extra'),
        Spec('extra__mppi_samples_1025_medium', 'grid_esdf_mppi', 'mpc',
             scenario='medium', planner_params={'mppi_samples': 1025},
             mode='extra'),
    ]


def final_specs():
    return [
        Spec('final__ego_mpc_speed_0.8', 'grid_esdf_ego', 'mpc',
             scenario='medium', planner_params={'cruise_speed_mps': 0.8},
             record=True, mode='final'),
        Spec('final__minco_opt_base', 'grid_esdf_minco_opt', 'mpc',
             scenario='medium', record=True, mode='final'),
        Spec('final__mppi_samples_513', 'grid_esdf_mppi', 'mpc',
             scenario='medium', planner_params={'mppi_samples': 513},
             record=True, mode='final'),
    ]


def apply_overrides(path, changes):
    original = path.read_text()
    content = yaml.safe_load(original)
    for key, value in changes.items():
        if key not in content:
            raise KeyError(f'unknown config key {key} in {path}')
        content[key] = value
    path.write_text(yaml.safe_dump(content, sort_keys=False,
                                   allow_unicode=True))
    return original


def parse_report(stdout):
    for line in reversed(stdout.splitlines()):
        try:
            value = json.loads(line)
        except ValueError:
            continue
        if isinstance(value, dict) and 'steps' in value:
            return value
    return {}


def run_spec(spec, output_root, timeout):
    run_dir = output_root / spec.label
    run_dir.mkdir(parents=True, exist_ok=True)
    snapshot = run_dir / 'navigation.json'
    snapshot.unlink(missing_ok=True)
    bag = run_dir / 'bag'
    if spec.record:
        shutil.rmtree(bag, ignore_errors=True)
    goal, duration = SCENARIOS[spec.scenario]
    originals = {}
    try:
        if spec.planner_params:
            path = PLANNER_ROOT / spec.planner / 'config.yaml'
            originals[path] = apply_overrides(path, spec.planner_params)
        if spec.controller_params:
            path = CONTROLLER_ROOT / spec.controller / 'config.yaml'
            originals[path] = apply_overrides(path, spec.controller_params)
        command = [
            str(SIM), '--config', str(CONFIG),
            '--planner', spec.planner, '--controller', spec.controller,
            '--goal', f'{goal[0]:.6f}', f'{goal[1]:.6f}',
            '--duration', f'{duration:.1f}', '--fast', '--profile',
            '--trace', '--snapshot', str(snapshot),
        ]
        if spec.record:
            command += ['--record', str(bag),
                        '--record-start-motion', '0.0',
                        '--record-stationary-stop', '60.0',
                        '--record-event-hold', '0.2']
        env = dict(os.environ, GZ_PARTITION=f'pure_nav_study_{spec.label}_{os.getpid()}')
        start = time.monotonic()
        result = subprocess.run(command, cwd=ROOT, capture_output=True,
                                text=True, timeout=timeout, env=env)
        wall = time.monotonic() - start
        report = parse_report(result.stdout)
        if report:
            report.update(
                name=spec.label, planner=spec.planner, controller=spec.controller,
                scenario=spec.scenario, goal=list(goal), duration=duration,
                planner_params=spec.planner_params,
                controller_params=spec.controller_params,
                returncode=result.returncode, wall_s=wall,
            )
            (run_dir / 'report.json').write_text(
                json.dumps(report, ensure_ascii=False) + '\n')
        (run_dir / 'stdout.log').write_text(result.stdout)
        (run_dir / 'stderr.log').write_text(result.stderr)
        return {
            'name': spec.label, 'mode': spec.mode, 'scenario': spec.scenario,
            'planner': spec.planner, 'controller': spec.controller,
            'planner_params': spec.planner_params,
            'controller_params': spec.controller_params,
            'record': spec.record, 'returncode': result.returncode,
            'wall_s': wall, 'data': report,
            'stderr_tail': result.stderr[-2000:],
        }
    finally:
        for path, original in originals.items():
            path.write_text(original)


def csv_row(entry):
    data = entry.get('data', {})
    row = {
        'name': entry['name'], 'mode': entry['mode'],
        'scenario': entry['scenario'], 'planner': entry['planner'],
        'controller': entry['controller'],
        'planner_params': json.dumps(entry['planner_params'], ensure_ascii=False),
        'controller_params': json.dumps(entry['controller_params'], ensure_ascii=False),
        'returncode': entry['returncode'], 'wall_s': f"{entry['wall_s']:.2f}",
    }
    for key in ('arrived', 'first_arrival_s', 'goal_distance_m',
                'path_length_m', 'valid_commands', 'local_calls',
                'local_ready', 'local_p50_ms', 'local_p95_ms',
                'recording_files', 'recording_packets', 'recording_dropped'):
        row[key] = data.get(key, '')
    stages = data.get('profile', {}).get('stages', {})
    for stage in ('global_plan', 'local_plan', 'control', 'dynamic_tracker',
                  'occupancy_mapper', 'physics', 'debug_snapshot'):
        values = stages.get(stage, {})
        row[f'{stage}_p95_ms'] = values.get('p95_ms', '')
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode',
                        choices=('matrix', 'tune', 'combine', 'validate',
                                 'validate_tune', 'extra', 'final', 'all'),
                        default='matrix')
    parser.add_argument('--output', type=Path,
                        default=ROOT / 'run/sim_study_20261224')
    parser.add_argument('--timeout', type=float, default=150.0)
    parser.add_argument('--only', action='append', default=[],
                        help='只运行标签包含该字符串的规格，可重复指定')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    specs = []
    if args.mode in ('matrix', 'all'):
        specs += matrix_specs()
    if args.mode in ('tune', 'all'):
        specs += tune_specs()
    if args.mode in ('combine', 'all'):
        specs += combination_specs()
    if args.mode in ('validate', 'all'):
        specs += validation_specs()
    if args.mode in ('validate_tune', 'all'):
        specs += validation_tune_specs()
    if args.mode in ('extra', 'all'):
        specs += extra_specs()
    if args.mode in ('final', 'all'):
        specs += final_specs()
    if args.only:
        specs = [spec for spec in specs
                 if any(term in spec.label for term in args.only)]
    results = []
    for spec in specs:
        print(f'RUN {spec.label}', flush=True)
        try:
            entry = run_spec(spec, args.output, args.timeout)
        except Exception as error:
            entry = {
                'name': spec.label, 'mode': spec.mode,
                'scenario': spec.scenario, 'planner': spec.planner,
                'controller': spec.controller,
                'planner_params': spec.planner_params,
                'controller_params': spec.controller_params,
                'record': spec.record, 'returncode': -1, 'wall_s': 0.0,
                'data': {}, 'stderr_tail': repr(error),
            }
            print(f'FAILED {spec.label}: {error}', flush=True)
        results.append(entry)
        data = entry['data']
        print(
            '  rc', entry['returncode'], 'wall', f"{entry['wall_s']:.1f}",
            'arrived', data.get('arrived'),
            't', data.get('first_arrival_s'),
            'err', data.get('goal_distance_m'),
            'path', data.get('path_length_m'),
            'p95', data.get('local_p95_ms'), flush=True)
        out = args.output / f'{args.mode}_results.json'
        out.write_text(json.dumps(results, ensure_ascii=False, indent=2) + '\n')
        if results:
            rows = [csv_row(entry) for entry in results]
            with (args.output / f'{args.mode}_results.csv').open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]),
                                        lineterminator='\n')
                writer.writeheader()
                writer.writerows(rows)


if __name__ == '__main__':
    main()
