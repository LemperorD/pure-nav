#!/usr/bin/env python3
"""Run the complete E4 vehicle-frame and mount-comparison experiment matrix."""
from __future__ import annotations

import argparse
import datetime
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts/simulation'))
import prepareGuganavSimulation as prepare  # noqa: E402
import score_mount  # noqa: E402

EXPERIMENT_ID = 'vehicle_frames_20261226'
DEFAULT_OUTPUT = ROOT / 'run/experiments' / EXPERIMENT_ID
BINARY = ROOT / 'bin/pure_nav_sim_navigation'


def git_value(*args: str) -> str:
    try:
        return subprocess.check_output(
            ['git', *args], cwd=ROOT, text=True, stderr=subprocess.DEVNULL
        ).strip()
    except Exception:
        return ''


def write_slope_ramp(sdf_path: Path) -> None:
    tree = ET.parse(sdf_path)
    world = tree.getroot().find('world')
    if world is None:
        raise RuntimeError(f'no world in {sdf_path}')
    ground = world.find("model[@name='ground_plane']")
    if ground is not None:
        pose = ground.find('pose')
        if pose is None:
            pose = ET.SubElement(ground, 'pose')
        pose.text = '0 0 -0.5 0 0 0'
    ramp = ET.SubElement(world, 'model', name='slope_ramp')
    ET.SubElement(ramp, 'static').text = 'true'
    ET.SubElement(ramp, 'pose').text = '0 0 -0.0496 0 -0.12 0'
    link = ET.SubElement(ramp, 'link', name='ramp_link')
    for tag in ('collision', 'visual'):
        element = ET.SubElement(link, tag, name=f'ramp_{tag}')
        geometry = ET.SubElement(element, 'geometry')
        box = ET.SubElement(geometry, 'box')
        ET.SubElement(box, 'size').text = '6 6 0.1'
    tree.write(sdf_path, encoding='utf-8', xml_declaration=True)


def prepare_scene(root: Path, mount: str, scene: str, world_name: str | None,
                  slope: bool = False) -> dict[str, str]:
    scene_dir = root / 'scenes' / mount / scene
    scene_dir.mkdir(parents=True, exist_ok=True)
    config = prepare.prepare(
        world_name, 'lidar_chassis_robot', 'red',
        scene_dir / f'{scene}.yaml', lidar_mount=mount)
    if slope:
        write_slope_ramp(config.with_suffix('.sdf'))
    return {
        'config': str(config),
        'sdf': str(config.with_suffix('.sdf')),
        'vehicle_frames': str(config.with_name('vehicle_frames.yaml')),
        'root': str(scene_dir),
        'world': world_name or scene,
    }


def run_simulation(root: Path, run_id: str, group: str, case: str,
                   mount: str, localization: str, scene: dict[str, str],
                   args: list[str], duration: float, seed: int | None,
                   mcu_profile: str,
                   options: dict | None = None) -> dict:
    raw_dir = root / 'raw' / group / mount
    raw_dir.mkdir(parents=True, exist_ok=True)
    suffix = f'{localization}_{case}'
    if seed is not None:
        suffix += f'_seed{seed}'
    log_path = raw_dir / f'{suffix}.jsonl'
    stdout_path = raw_dir / f'{suffix}.stdout.log'
    stderr_path = raw_dir / f'{suffix}.stderr.log'
    command_path = raw_dir / f'{suffix}.command.json'
    snapshot_path = raw_dir / f'{suffix}.navigation.json'
    command = [
        str(BINARY), '--config', scene['config'],
        '--snapshot', str(snapshot_path),
        '--localization', localization,
        '--duration', str(duration), '--fast',
        '--mount-log', str(log_path),
        '--mcu-profile', mcu_profile,
    ]
    if seed is not None:
        command += ['--seed', str(seed)]
    command += args
    command_path.write_text(json.dumps(command, indent=2) + '\n')
    env = dict(os.environ)
    env.update({
        'GZ_PARTITION': f'pn_e4_{os.getpid()}_{run_id}',
        'OMP_NUM_THREADS': '1',
        'OPENBLAS_NUM_THREADS': '1',
    })
    started = time.monotonic()
    with stdout_path.open('w') as out, stderr_path.open('w') as err:
        result = subprocess.run(
            command, cwd=ROOT, env=env, stdout=out, stderr=err,
            timeout=600)
    wall_s = time.monotonic() - started
    if result.returncode != 0:
        raise RuntimeError(
            f'{run_id} failed rc={result.returncode}: '
            f'{stderr_path.read_text()[-800:]}')
    lines = [line for line in stdout_path.read_text().splitlines() if line.strip()]
    summary = {}
    if lines:
        try:
            summary = json.loads(lines[-1])
        except json.JSONDecodeError:
            summary = {}
    entry = {
        'id': run_id,
        'group': group,
        'case': case,
        'mount': mount,
        'localization': localization,
        'world': scene['world'],
        'scene_config': str(Path(scene['config']).relative_to(root)),
        'vehicle_frames': str(
            Path(scene['vehicle_frames']).relative_to(root)),
        'seed': seed,
        'mcu_profile': mcu_profile,
        'duration_s': duration,
        'wall_s': round(wall_s, 3),
        'options': options or {},
        'command': command,
        'log': str(log_path.relative_to(root)),
        'stdout_log': str(stdout_path.relative_to(root)),
        'stderr_log': str(stderr_path.relative_to(root)),
        'summary': summary,
    }
    print(
        f'PASS {run_id} mount={mount} loc={localization} '
        f'wall={wall_s:.2f}s', flush=True)
    return entry


def copy_config_snapshots(root: Path) -> list[str]:
    config_dir = root / 'config'
    config_dir.mkdir(parents=True, exist_ok=True)
    copied = []
    for relative in [
        'navigation.yaml', 'vehicle_frames.yaml', 'simulation.yaml',
        'slam/pointlio.yaml', 'perception/dynamic_tracker.yaml',
    ]:
        source = ROOT / 'config' / relative
        if source.exists():
            target = config_dir / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
            copied.append(str(target.relative_to(root)))
    return copied


def save_git_state(root: Path) -> dict:
    state_dir = root / 'git_state'
    state_dir.mkdir(parents=True, exist_ok=True)
    head = git_value('rev-parse', 'HEAD')
    status = git_value('status', '--short')
    diff = git_value('diff')
    (state_dir / 'head.txt').write_text(head + '\n')
    (state_dir / 'status.txt').write_text(status + '\n')
    (state_dir / 'diff.patch').write_text(diff)
    return {
        'head': head,
        'status': status,
        'dirty': bool(status),
        'diff_file': str((state_dir / 'diff.patch').relative_to(root)),
    }


def build_manifest(root: Path, runs: list[dict], scenes: dict,
                   configs: list[str], git_state: dict) -> dict:
    manifest = {
        'experiment_id': EXPERIMENT_ID,
        'created_at': datetime.datetime.now().astimezone().isoformat(),
        'host': platform.node(),
        'binary': str(BINARY),
        'git': git_state,
        'config_snapshots': configs,
        'scenes': scenes,
        'notes': [
            'E4-Kin uses --localization imu_fixture with Gazebo '
            'front_mid360 truth passed through SimMcu 243B -> parser -> '
            'decodeFeedback -> VehicleFrameState -> applyTrackingFromBase.',
            'E4-LIO uses real Point-LIO with local-frame rawScan and '
            'front_mid360_imu physics samples (1 kHz), CPU fallback '
            '32x360 instantaneous scan, stride=3, range noise 0.01 m, '
            'seed-varied runs.',
            'No per-frame truth alignment is applied during scoring; only '
            'a fixed initial/session IMU world transform is used by the '
            'simulation driver.',
        ],
        'runs': runs,
    }
    (root / 'manifest.json').write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + '\n')
    return manifest


def run_experiments(root: Path, only: set[str], seeds: list[int]) -> None:
    scenes: dict[str, dict[str, str]] = {}
    for mount in ('chassis', 'gimbal'):
        scenes[f'{mount}/rmul'] = prepare_scene(
            root, mount, 'rmul', 'rmul_2026')
        if 'kin' in only:
            scenes[f'{mount}/slope'] = prepare_scene(
                root, mount, 'slope', None, slope=True)
        if 'lio' in only:
            scenes[f'{mount}/rmuc'] = prepare_scene(
                root, mount, 'rmuc', 'rmuc2027_official')
    configs = copy_config_snapshots(root)
    git_state = save_git_state(root)
    runs: list[dict] = []

    def add(group: str, case: str, mount: str, localization: str,
            scene_key: str, args: list[str], duration: float,
            seed: int | None = None, mcu_profile: str = 'si_contract',
            options: dict | None = None) -> None:
        run_id = f'{group}_{mount}_{localization}_{case}' + (
            f'_seed{seed}' if seed is not None else '')
        entry = run_simulation(
            root, run_id, group, case, mount, localization,
            scenes[scene_key], args, duration, seed, mcu_profile, options)
        runs.append(entry)
        manifest = build_manifest(root, runs, scenes, configs, git_state)
        return manifest

    if 'kin' in only:
        kin_cases = [
            ('static', 'rmul', ['--ego-pattern', 'straight',
                                '--ego-speed', '0.0'], 1.5),
            ('straight', 'rmul', ['--ego-pattern', 'straight',
                                  '--ego-speed', '0.4'], 2.0),
            ('spin2', 'rmul', ['--ego-pattern', 'spin',
                               '--spin-rate', '2.0'], 2.0),
            ('spin4', 'rmul', ['--ego-pattern', 'spin',
                               '--spin-rate', '4.0'], 2.0),
            ('translate_spin', 'rmul',
             ['--ego-pattern', 'translate_spin', '--ego-speed', '0.4',
              '--spin-rate', '2.0'], 2.0),
            ('gimbal_sweep', 'rmul',
             ['--ego-pattern', 'spin', '--spin-rate', '2.0',
              '--gimbal-mode', 'sweep',
              '--gimbal-sweep-amplitude', '0.6',
              '--gimbal-sweep-frequency-hz', '0.25'], 2.0),
            ('slope', 'slope', ['--ego-pattern', 'straight',
                                '--ego-speed', '0.0'], 1.5),
        ]
        for mount in ('chassis', 'gimbal'):
            for case, scene, args, duration in kin_cases:
                add('kin', case, mount, 'imu_fixture',
                    f'{mount}/{scene}', args, duration)

    if 'lio' in only:
        lio_cases = [
            ('straight', 'rmul',
             ['--ego-pattern', 'straight', '--ego-speed', '0.4'], 4.0),
            ('spin2', 'rmul',
             ['--ego-pattern', 'spin', '--spin-rate', '2.0'], 4.0),
            ('spin4', 'rmul',
             ['--ego-pattern', 'spin', '--spin-rate', '4.0'], 4.0),
            ('translate_spin_hold', 'rmul',
             ['--ego-pattern', 'translate_spin', '--ego-speed', '0.4',
              '--spin-rate', '2.0'], 4.0),
            ('rmuc_route', 'rmuc',
             ['--ego-pattern', 'circle', '--ego-speed', '0.5',
              '--ego-radius', '1.0'], 2.0),
        ]
        common = ['--lio-scan-period-ms', '100', '--lio-point-stride', '3',
                  '--lidar-noise-m', '0.01']
        for mount in ('chassis', 'gimbal'):
            for case, scene, args, duration in lio_cases:
                for seed in seeds:
                    add('lio', case, mount, 'lio', f'{mount}/{scene}',
                        args + common, duration,
                        seed=seed)
            for bias_ms in (10, 20):
                add('lio', f'spin4_time_bias_{bias_ms}ms', mount, 'lio',
                    f'{mount}/rmul',
                    ['--ego-pattern', 'spin', '--spin-rate', '4.0']
                    + common
                    + ['--scan-time-bias-ms', str(bias_ms)],
                    2.0, seed=11)

    if 'fault' in only:
        fault_conditions = [
            ('nominal', []),
            ('delay_20ms', ['--mcu-delay-ms', '20']),
            ('delay_50ms', ['--mcu-delay-ms', '50']),
            ('drop_5pct', ['--mcu-drop-rate', '0.05']),
            ('drop_20pct', ['--mcu-drop-rate', '0.20']),
            ('zero_bias_1deg', ['--mcu-zero-bias-deg', '1.0']),
            ('disconnect', ['--mcu-disconnect-at-s', '1.0']),
        ]
        motion = ['--ego-pattern', 'translate_spin', '--ego-speed', '0.5',
                  '--spin-rate', '2.5']
        for localization in ('imu_fixture', 'lio'):
            for mount in ('chassis', 'gimbal'):
                for condition, extra in fault_conditions:
                    args = motion + extra
                    if localization == 'lio':
                        args += ['--lio-scan-period-ms', '100',
                                 '--lio-point-stride', '3',
                                 '--lidar-noise-m', '0.01',
                                 '--lio-imu-history-ms', '500']
                    add('fault', condition, mount, localization,
                        f'{mount}/rmul', args, 2.0, seed=11,
                        options={'mcu_disconnect_at_s':
                                 1.0 if condition == 'disconnect' else -1.0,
                                 'motion': 'translate_spin',
                                 'speed_mps': 0.5,
                                 'spin_rate_rps': 2.5})

    if 'switch' in only:
        switch_args = ['--ego-pattern', 'spin', '--spin-rate', '2.0',
                       '--ego-stop-at-s', '0.3',
                       '--mount-switch-at-s', '0.1',
                       '--gimbal-mode', 'fixed']
        for localization in ('imu_fixture', 'lio'):
            for mount in ('chassis', 'gimbal'):
                args = list(switch_args)
                if localization == 'lio':
                    args += ['--lio-scan-period-ms', '100',
                             '--lio-point-stride', '3',
                             '--lidar-noise-m', '0.01']
                add('switch', 'runtime_static_switch', mount, localization,
                    f'{mount}/rmul', args, 2.5, seed=11,
                    options={'switch_at_s': 0.1, 'stop_at_s': 0.3})

    if 'firmware_snapshot' in only:
        for mount in ('chassis', 'gimbal'):
            for profile in ('si_contract', 'firmware_snapshot'):
                profile_args = [
                    '--ego-pattern', 'translate_spin',
                    '--ego-speed', '0.5', '--spin-rate', '2.0',
                    '--drive-from-mcu']
                add('firmware_snapshot', f'drive_{profile}', mount,
                    'imu_fixture', f'{mount}/rmul', profile_args, 1.0,
                    seed=11, mcu_profile=profile,
                    options={'drive_from_mcu': True,
                             'speed_mps': 0.5, 'spin_rate_rps': 2.0})

    build_manifest(root, runs, scenes, configs, git_state)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument('--only', default='',
                        help='comma-separated groups: '
                             'kin,lio,fault,switch,firmware_snapshot')
    parser.add_argument('--seeds', default='11,23,47')
    parser.add_argument('--score-only', action='store_true')
    args = parser.parse_args()
    root = args.root.resolve()
    root.mkdir(parents=True, exist_ok=True)
    if args.score_only:
        metrics = score_mount.score_experiment(root)
        print(f"scored {metrics['run_count']} runs")
        return 0
    seeds = [int(value) for value in args.seeds.split(',') if value.strip()]
    if not seeds:
        raise SystemExit('at least one seed is required')
    all_groups = {'kin', 'lio', 'fault', 'switch', 'firmware_snapshot'}
    only = all_groups if not args.only else {
        value.strip() for value in args.only.split(',') if value.strip()}
    if not only <= all_groups:
        raise SystemExit(f'unknown groups: {sorted(only - all_groups)}')
    if args.only and (root / 'manifest.json').exists():
        previous = json.loads((root / 'manifest.json').read_text())
        kept = [run for run in previous.get('runs', [])
                if run.get('group') not in only]
    else:
        kept = []
        for name in ('raw', 'scenes', 'config', 'git_state'):
            target = root / name
            if target.exists():
                shutil.rmtree(target)
    # Partial group reruns are supported by merging into an existing manifest.
    if kept:
        existing = json.loads((root / 'manifest.json').read_text())
        run_experiments(root, only, seeds)
        merged = json.loads((root / 'manifest.json').read_text())
        merged['runs'] = kept + merged.get('runs', [])
        scenes = dict(existing.get('scenes', {}))
        scenes.update(merged.get('scenes', {}))
        merged['scenes'] = scenes
        (root / 'manifest.json').write_text(
            json.dumps(merged, indent=2, ensure_ascii=False) + '\n')
    else:
        run_experiments(root, only, seeds)
    metrics = score_mount.score_experiment(root)
    print(f"E4 complete: {metrics['run_count']} runs -> {root}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
