#!/usr/bin/env python3
"""Run the complete E3 rendered-vision experiment matrix and write artifacts."""
from __future__ import annotations

import argparse
import base64
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts/simulation'))
import prepareGuganavSimulation as prepare  # noqa: E402
import score_vision as score  # noqa: E402

EXPERIMENT_ID = 'vision_sim_20261226'
BINARY = ROOT / 'bin/pure_nav_sim_navigation'
WORLD_ORDER = [
    'empty', 'room_207', 'rmul_2024', 'rmul_2025', 'rmul_2026',
    'rmul_2027', 'rmuc_2024', 'rmuc_2025', 'rmuc_2026',
    'rmuc2027_official', 'rmul_2026_embedded', 'default', 'ignition',
]


def hash_file(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def git_value(*args):
    try:
        return subprocess.check_output(['git', *args], cwd=ROOT,
                                       text=True).strip()
    except Exception:
        return ''


def write_vision_config(path, mode, enemy_team):
    base = (ROOT / 'config/simulation/vision_rendered.yaml').read_text()
    lines = []
    for line in base.splitlines():
        if line.startswith('mode:'):
            line = f'mode: {mode}'
        elif line.startswith('enemy_team:'):
            line = f'enemy_team: {enemy_team}'
        lines.append(line)
    path.write_text('\n'.join(lines) + '\n')


def patch_dark_rune_scene(sdf_path):
    """Dark arena fixture for rune_v8 domain gap (keeps rune emissives)."""
    tree = ET.parse(sdf_path)
    world = tree.getroot().find('world')
    scene = world.find('scene')
    if scene is None:
        scene = ET.SubElement(world, 'scene')
    for tag, text in (('ambient', '0.03 0.03 0.04 1'),
                      ('background', '0.01 0.01 0.015 1'),
                      ('shadows', 'false'), ('grid', 'false')):
        item = scene.find(tag)
        if item is None:
            item = ET.SubElement(scene, tag)
        item.text = text
    for light in world.findall('light'):
        diffuse = light.find('diffuse')
        if diffuse is not None:
            diffuse.text = '0.08 0.08 0.08 1'
        specular = light.find('specular')
        if specular is not None:
            specular.text = '0.02 0.02 0.02 1'
    for material in world.findall('.//material'):
        ambient = material.find('ambient')
        diffuse = material.find('diffuse')
        if ambient is not None and diffuse is not None and \
                material.find('emissive') is None:
            ambient.text = '0.02 0.02 0.025 1'
            diffuse.text = '0.03 0.03 0.035 1'
    tree.write(sdf_path, encoding='utf-8', xml_declaration=True)


def add_stationary_target_scenario(config_path, target_pose, heading):
    config = yaml.safe_load(config_path.read_text())
    config['scenario'] = {
        'enabled': True,
        'actors': [{
            'model': 'autoaim_target_robot',
            'chassis_link': 'chassis',
            'motion': 'stationary',
            'center_m': [float(v) for v in target_pose[:3]],
            'amplitude_m': 0.0,
            'angular_frequency_radps': 1.0,
            'phase_rad': 0.0,
            'max_speed_mps': 1.0,
            'heading_rad': float(heading),
            'linear_speed_mps': 0.2,
            'stop_duration_s': 3.0,
        }],
    }
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))


def decode_snapshot_image(snapshot, output_jpg):
    encoded = snapshot['image']['data_url']
    raw = base64.b64decode(encoded.split(',', 1)[1])
    Path(output_jpg).write_bytes(raw)
    image = Image.open(output_jpg).convert('RGB')
    pixels = np.array(image, dtype=np.float32)
    luma = (0.299 * pixels[:, :, 0] + 0.587 * pixels[:, :, 1]
            + 0.114 * pixels[:, :, 2])
    p99 = float(np.percentile(luma, 99))
    std = float(np.std(luma))
    return image, p99, std


def draw_overlay(snapshot, image, output_jpg):
    canvas = image.copy()
    draw = ImageDraw.Draw(canvas)
    original_w = max(1.0, float(snapshot['image']['width']))
    original_h = max(1.0, float(snapshot['image']['height']))
    width, height = canvas.size
    sx = width / original_w
    sy = height / original_h
    colors = {0: (40, 160, 255), 1: (255, 60, 60), 6: (255, 180, 40)}
    for index, det in enumerate(snapshot.get('detections', [])):
        box = det.get('box', [0, 0, 0, 0])
        x0, y0 = box[0] * sx, box[1] * sy
        x1, y1 = (box[0] + box[2]) * sx, (box[1] + box[3]) * sy
        color = colors.get(det.get('color_id'), (60, 255, 80))
        draw.rectangle((x0, y0, x1, y1), outline=color, width=3)
        for kp in det.get('keypoints', []):
            px, py = kp[0] * sx, kp[1] * sy
            draw.ellipse((px - 3, py - 3, px + 3, py + 3), fill=(255, 255, 0))
        label = (f"#{index} cls={det.get('class_id')} "
                 f"col={det.get('color_id')} conf={det.get('confidence', 0):.2f}")
        draw.text((max(2, x0), max(2, y0 - 14)), label, fill=color)
    sol = snapshot.get('solution', {})
    info = (f"src={snapshot.get('source')} mode={snapshot.get('mode')} "
            f"sol={sol.get('status')} dets={len(snapshot.get('detections', []))}")
    draw.text((10, 10), info, fill=(255, 255, 255))
    canvas.save(output_jpg, quality=85)


def run_sim(config_path, aim_config_path, log_path, snapshot_path, duration,
            label, timeout_s=180, camera_smoke=False, settle_steps=None):
    env = dict(os.environ)
    env.update({
        'GZ_PARTITION': f'pn_e3_{os.getpid()}_{label}',
        'OMP_NUM_THREADS': '1',
        'OPENBLAS_NUM_THREADS': '1',
    })
    command = [
        str(BINARY), '--config', str(config_path),
        '--duration', str(duration),
        '--snapshot', str(snapshot_path.parent / 'nav.json'),
        '--autoaim-config', str(aim_config_path),
        '--autoaim-snapshot', str(snapshot_path),
        '--autoaim-log', str(log_path),
    ]
    if camera_smoke:
        command.append('--camera-smoke')
    if settle_steps is not None:
        command.extend(['--settle-steps', str(settle_steps)])
    started = time.monotonic()
    stdout_path = log_path.parent / 'stdout.log'
    stderr_path = log_path.parent / 'stderr.log'
    best = None
    best_score = -1
    frames_seen = set()
    with stdout_path.open('w') as out, stderr_path.open('w') as err:
        process = subprocess.Popen(command, cwd=ROOT, env=env,
                                   stdout=out, stderr=err)
        try:
            deadline = started + timeout_s
            while process.poll() is None and time.monotonic() < deadline:
                try:
                    data = json.loads(snapshot_path.read_text())
                    image = data.get('image', {})
                    seq = image.get('sequence')
                    if data.get('source') == 'simulation_gazebo_camera' and \
                            image.get('data_url', '').startswith(
                                'data:image/jpeg;base64,'):
                        if seq is not None:
                            frames_seen.add(seq)
                        sol = data.get('solution', {}).get('status', 0)
                        dets = len(data.get('detections', []))
                        quality = (dets > 0) * 4 + (sol == 1) * 2 + 1
                        if quality >= best_score:
                            best_score = quality
                            best = data
                except (OSError, ValueError, KeyError):
                    pass
                time.sleep(0.03)
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                raise RuntimeError(f'{label}: simulation timed out')
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=10)
    elapsed = time.monotonic() - started
    if process.returncode != 0:
        raise RuntimeError(
            f'{label}: exit {process.returncode}\n'
            f'{(stderr_path.read_text())[-2000:]}')
    if not log_path.exists() or not log_path.stat().st_size:
        raise RuntimeError(f'{label}: empty autoaim log')
    return best, elapsed, len(frames_seen), command


def load_unique_records(log_path):
    records = [json.loads(line) for line in
               Path(log_path).read_text().splitlines() if line.strip()]
    # Use records with new image sequence for metrics; keep chronological order.
    unique = []
    seen = set()
    for rec in records:
        seq = rec.get('image_sequence')
        if rec.get('duplicate') and seq in seen:
            continue
        if seq in seen:
            continue
        seen.add(seq)
        unique.append(rec)
    return records, unique


def save_case_images(snapshot, output_root, case, kind='raw'):
    if snapshot is None:
        return None, None
    raw_dir = output_root / ('worlds' if kind == 'world' else 'camera_raw')
    ov_dir = output_root / 'camera_overlay'
    raw_dir.mkdir(parents=True, exist_ok=True)
    ov_dir.mkdir(parents=True, exist_ok=True)
    raw_path = raw_dir / f'{case}.jpg'
    image, p99, std = decode_snapshot_image(snapshot, raw_path)
    if kind == 'world':
        return raw_path, {'brightness_p99': p99, 'brightness_std': std}
    overlay_path = ov_dir / f'{case}_overlay.jpg'
    draw_overlay(snapshot, image, overlay_path)
    return raw_path, overlay_path


def run_world_smoke(output_root, reports):
    scenes = output_root / 'scenes'
    logs = output_root / 'logs'
    worlds_dir = output_root / 'worlds'
    worlds_dir.mkdir(parents=True, exist_ok=True)
    results = []
    for world in WORLD_ORDER:
        for team in ('red', 'blue'):
            case = f'{world}_{team}'
            case_dir = scenes / case
            case_dir.mkdir(parents=True, exist_ok=True)
            log_dir = logs / case
            log_dir.mkdir(parents=True, exist_ok=True)
            extra = {}
            if world == 'rmuc2027_official':
                extra['outpost'] = True
            config = prepare.prepare(
                world, 'lidar_chassis_robot', team,
                case_dir / 'simulation.yaml', render_sensors=True, **extra)
            config_data = yaml.safe_load(config.read_text())
            sdf = config.with_suffix('.sdf')
            snapshot_path, elapsed, frames, command = run_sim(
                config, ROOT / 'config/simulation/autoaim.yaml',
                log_dir / 'autoaim.jsonl', log_dir / 'autoaim.json',
                0.0, case, timeout_s=120, camera_smoke=True,
                settle_steps=60)
            raw_path, stats = save_case_images(
                snapshot_path, output_root, case, kind='world')
            if stats is None:
                # Retry once with a longer duration to absorb slow map loads.
                snapshot_path, elapsed, frames, command = run_sim(
                    config, ROOT / 'config/simulation/autoaim.yaml',
                    log_dir / 'autoaim.jsonl', log_dir / 'autoaim.json',
                    0.0, case, timeout_s=120, camera_smoke=True,
                    settle_steps=120)
                raw_path, stats = save_case_images(
                    snapshot_path, output_root, case, kind='world')
            if stats is None:
                raise RuntimeError(f'{case}: no rendered camera frame')
            diagnostics = snapshot_path.get('diagnostics', {})
            black = stats['brightness_p99'] < 8.0
            entry = {
                'world': world, 'team': team, 'generated': True,
                'camera_ok': True, 'frames_observed': frames,
                'brightness_p99': round(stats['brightness_p99'], 3),
                'brightness_std': round(stats['brightness_std'], 3),
                'diagnostics_brightness_p99': diagnostics.get('brightness_p99'),
                'black_screen': black,
                'image': str(raw_path.relative_to(output_root)),
                'wall_s': round(elapsed, 2),
                'config': str(config.relative_to(output_root)),
                'command': command,
            }
            results.append(entry)
            print(f'[E3-Map] {case}: p99={entry["brightness_p99"]:.1f} '
                  f'std={entry["brightness_std"]:.1f} black={black}',
                  flush=True)
    reports['worlds'] = results
    return results


def run_vehicle(output_root, reports):
    scenes = output_root / 'scenes'
    logs = output_root / 'logs'
    results = []
    for enemy_team in ('blue', 'red'):
        player = 'red' if enemy_team == 'blue' else 'blue'
        for distance in (1.5, 3.0, 5.0):
            case = f'vehicle_{enemy_team}_{distance:.1f}m'
            case_dir = scenes / case
            case_dir.mkdir(parents=True, exist_ok=True)
            log_dir = logs / case
            log_dir.mkdir(parents=True, exist_ok=True)
            config = prepare.prepare(
                'empty', 'lidar_chassis_robot', player,
                case_dir / 'simulation.yaml', render_sensors=True,
                target_robot=True, target_distance=distance)
            spawn = prepare._spawn_for('empty', player)
            yaw = float(spawn['yaw'])
            tx = float(spawn['x_pose']) + distance * math.cos(yaw)
            ty = float(spawn['y_pose']) + distance * math.sin(yaw)
            add_stationary_target_scenario(
                config, [tx, ty, float(spawn['z_pose'])], yaw + math.pi)
            vision = case_dir / 'vision.yaml'
            write_vision_config(vision, 'vehicle', enemy_team)
            snapshot_path, elapsed, frames, command = run_sim(
                config, vision, log_dir / 'autoaim.jsonl',
                log_dir / 'autoaim.json', 2.0, case, timeout_s=120)
            records, unique = load_unique_records(log_dir / 'autoaim.jsonl')
            world = ET.parse(config.with_suffix('.sdf')).getroot().find('world')
            model = world.find("model[@name='autoaim_target_robot']")
            visible_frames = 0
            matched_frames = 0
            color_ok = 0
            class_ok = 0
            distance_errors = []
            axis_errors = []
            tracking_frames = 0
            detection_frames = 0
            for rec in unique:
                visible, matches = score.match_detections_to_armors(rec, model)
                if visible:
                    visible_frames += 1
                if rec.get('detections'):
                    detection_frames += 1
                if matches:
                    matched_frames += 1
                    match = matches[0]
                    if match['detection'].get('color_id') == (
                            1 if enemy_team == 'red' else 0):
                        color_ok += 1
                    if match['detection'].get('class_id') == 3:
                        class_ok += 1
                    cam = np.array(rec['camera_pose']['position'])
                    est = np.array(rec['target']['pose']['position'])
                    est_range = float(np.linalg.norm(est - cam))
                    distance_errors.append(
                        abs(est_range - match['armor']['distance_m']))
                if rec['target'].get('tracking') in (2, 3):
                    tracking_frames += 1
                if rec.get('solution', {}).get('status') == 1 and visible:
                    err = score.camera_axis_error_deg(rec, model)
                    if err is not None:
                        axis_errors.append(err)
            if snapshot_path is None:
                snapshot_path = json.loads((log_dir / 'autoaim.json').read_text())
            raw_path, overlay_path = save_case_images(
                snapshot_path, output_root, case)
            metrics = {
                'case': case, 'enemy_team': enemy_team,
                'player_team': player, 'distance_m': distance,
                'unique_frames': len(unique),
                'visible_frames': visible_frames,
                'detection_frames': detection_frames,
                'matched_frames': matched_frames,
                'recall': (matched_frames / visible_frames
                           if visible_frames else None),
                'color_accuracy': (color_ok / matched_frames
                                   if matched_frames else None),
                'number_class_accuracy': (class_ok / matched_frames
                                          if matched_frames else None),
                'pnp_range_error_mean_m': (float(np.mean(distance_errors))
                                           if distance_errors else None),
                'pnp_range_error_rmse_m': score.rmse(distance_errors),
                'tracking_coverage': (tracking_frames / len(unique)
                                      if unique else None),
                'boresight_error_p95_deg': score.percentile(axis_errors, .95),
                'boresight_error_mean_deg': (float(np.mean(axis_errors))
                                             if axis_errors else None),
                'raw_image': str(raw_path.relative_to(output_root)),
                'overlay_image': str(overlay_path.relative_to(output_root)),
                'wall_s': round(elapsed, 2), 'command': command,
            }
            results.append(metrics)
            print(f'[E3-Vehicle] {case}: recall={metrics["recall"]} '
                  f'track={metrics["tracking_coverage"]} '
                  f'color={metrics["color_accuracy"]} '
                  f'axis95={metrics["boresight_error_p95_deg"]}', flush=True)
    reports['vehicle'] = results
    return results


def run_outpost(output_root, reports):
    scenes = output_root / 'scenes'
    logs = output_root / 'logs'
    results = []
    for height_mode in ('equal', 'tiered'):
        for direction in (1, -1):
            tag = 'fwd' if direction > 0 else 'rev'
            case = f'outpost_{height_mode}_{tag}'
            case_dir = scenes / case
            case_dir.mkdir(parents=True, exist_ok=True)
            log_dir = logs / case
            log_dir.mkdir(parents=True, exist_ok=True)
            config = prepare.prepare(
                'empty', 'lidar_chassis_robot', 'red',
                case_dir / 'simulation.yaml', render_sensors=True,
                outpost=True, outpost_height_mode=height_mode,
                outpost_team='blue', outpost_direction=direction,
                outpost_anchor=[1.8, 0.0, 0.62, 0.0, 0.0, math.pi])
            vision = case_dir / 'vision.yaml'
            write_vision_config(vision, 'outpost', 'blue')
            snapshot_path, elapsed, frames, command = run_sim(
                config, vision, log_dir / 'autoaim.jsonl',
                log_dir / 'autoaim.json', 4.0, case, timeout_s=120)
            all_records, unique = load_unique_records(
                log_dir / 'autoaim.jsonl')
            velocity_errors = []
            phase_errors = []
            for rec in all_records:
                for rotor in rec.get('rotors', []):
                    if rotor.get('simulation_time_s', 0) < 0.3:
                        continue
                    velocity_errors.append(
                        rotor['measured_velocity_radps']
                        - rotor['theoretical_velocity_radps'])
                    phase_errors.append(
                        rotor['measured_angle_rad']
                        - rotor['theoretical_angle_rad'])
            outpost_frames = [r for r in unique if r['target'].get('outpost')]
            face_mask = 0
            height_errors = []
            center_errors = []
            omega_errors = []
            for rec in outpost_frames:
                state = rec['target']['outpost']
                face_mask |= int(state.get('observed_face_mask', 0))
                truth_heights = score.outpost_truth_heights(rec)
                est_heights = sorted(state.get('armor_z', []))
                if len(truth_heights) == 3 and len(est_heights) == 3:
                    height_errors.extend(
                        [a - b for a, b in zip(est_heights, truth_heights)])
                centers = score.outpost_truth_centers(rec)
                if centers:
                    true_center = np.mean(centers, axis=0)
                    est_center = np.array(state.get('center', [0, 0, 0]))
                    center_errors.append(
                        float(np.linalg.norm(est_center - true_center)))
                omega_errors.append(
                    float(state.get('angular_speed_rps', 0.0))
                    - float(0.8 * math.pi * direction))
            if snapshot_path is None:
                snapshot_path = json.loads((log_dir / 'autoaim.json').read_text())
            raw_path, overlay_path = save_case_images(
                snapshot_path, output_root, case)
            metrics = {
                'case': case, 'height_mode': height_mode,
                'direction': direction,
                'unique_frames': len(unique),
                'rotor_velocity_rmse_radps': score.rmse(velocity_errors),
                'rotor_phase_rmse_rad': score.rmse(
                    [abs(v) for v in phase_errors]),
                'rotor_phase_p95_rad': score.percentile(
                    [abs(v) for v in phase_errors], .95),
                'rotor_phase_max_rad': (max(abs(v) for v in phase_errors)
                                        if phase_errors else None),
                'outpost_state_frames': len(outpost_frames),
                'tracking_coverage': (
                    sum(1 for r in unique if r['target'].get('tracking')
                        in (2, 3)) / len(unique) if unique else None),
                'valid_solutions': sum(1 for r in unique
                                       if r.get('solution', {}).get('status') == 1),
                'observed_face_mask': face_mask,
                'observed_faces': bin(face_mask).count('1'),
                'height_rmse_m': score.rmse(height_errors),
                'center_rmse_m': score.rmse(center_errors),
                'omega_bias_radps': (float(np.mean(omega_errors))
                                     if omega_errors else None),
                'raw_image': str(raw_path.relative_to(output_root)),
                'overlay_image': str(overlay_path.relative_to(output_root)),
                'wall_s': round(elapsed, 2), 'command': command,
            }
            results.append(metrics)
            print(f'[E3-Outpost] {case}: vel_rmse='
                  f'{metrics["rotor_velocity_rmse_radps"]:.5f} '
                  f'phase_p95={metrics["rotor_phase_p95_rad"]:.4f} '
                  f'faces={metrics["observed_faces"]} '
                  f'track={metrics["tracking_coverage"]}', flush=True)
    reports['outpost'] = results
    return results


def rune_prediction_error(record, records_by_time):
    state = record.get('target', {}).get('rune')
    if not state:
        return None
    horizon = float(state.get('horizon_s', 0.0))
    if horizon <= 0:
        return None
    target_time = float(record['sim_time_s']) + horizon
    future = min(records_by_time.values(),
                 key=lambda r: abs(float(r['sim_time_s']) - target_time))
    if abs(float(future['sim_time_s']) - target_time) > 0.06:
        return None
    center, blades = score.blade_target_positions(future)
    if center is None or not blades:
        return None
    predicted = np.array(state.get('predicted_position', [0, 0, 0]))
    v_pred = predicted - center
    if np.linalg.norm(v_pred) < 1e-5:
        return None
    best = None
    for _name, pos in blades:
        v_act = np.array(pos) - center
        denom = np.linalg.norm(v_pred) * np.linalg.norm(v_act)
        if denom < 1e-6:
            continue
        cos_angle = max(-1.0, min(1.0, float(np.dot(v_pred, v_act) / denom)))
        angle = math.degrees(math.acos(cos_angle))
        if best is None or angle < best:
            best = angle
    return best


def run_rune(output_root, reports):
    scenes = output_root / 'scenes'
    logs = output_root / 'logs'
    results = []
    cases = [
        ('rune_small_fwd', 'rune_small', 'small', 1, 0.0, 0.0, 0.0, False),
        ('rune_small_rev', 'rune_small', 'small', -1, 0.0, 0.0, 0.0, False),
        ('rune_large_min', 'rune_large', 'large', 1, 0.780, 1.884, 0.0, False),
        ('rune_large_mid', 'rune_large', 'large', 1, 0.9125, 1.942, 0.0, False),
        ('rune_large_max', 'rune_large', 'large', 1, 1.045, 2.000, 0.0, False),
        ('rune_small_bright_baseline', 'rune_small', 'small', 1, 0.0, 0.0,
         0.0, True),
    ]
    for (case, mode, rune_mode, direction, amplitude, frequency, phase,
         bright_baseline) in cases:
        case_dir = scenes / case
        case_dir.mkdir(parents=True, exist_ok=True)
        log_dir = logs / case
        log_dir.mkdir(parents=True, exist_ok=True)
        config = prepare.prepare(
            'empty', 'lidar_chassis_robot', 'red',
            case_dir / 'simulation.yaml', render_sensors=True,
            rune=True, rune_team='blue',
            rune_anchor=[4.5, 0.0, 0.88, 0.0, 0.0, math.pi],
            rune_mode=rune_mode, rune_direction=direction,
            rune_amplitude=amplitude, rune_frequency=frequency,
            rune_phase=phase)
        if not bright_baseline:
            patch_dark_rune_scene(config.with_suffix('.sdf'))
        vision = case_dir / 'vision.yaml'
        write_vision_config(vision, mode, 'blue')
        duration = 2.5 if bright_baseline else 4.5
        snapshot_path, elapsed, frames, command = run_sim(
            config, vision, log_dir / 'autoaim.jsonl',
            log_dir / 'autoaim.json', duration, case, timeout_s=150)
        all_records, unique = load_unique_records(
            log_dir / 'autoaim.jsonl')
        velocity_errors = []
        phase_errors = []
        for rec in all_records:
            for rotor in rec.get('rotors', []):
                if rotor.get('simulation_time_s', 0) < 0.3:
                    continue
                velocity_errors.append(
                    rotor['measured_velocity_radps']
                    - rotor['theoretical_velocity_radps'])
                phase_errors.append(
                    rotor['measured_angle_rad']
                    - rotor['theoretical_angle_rad'])
        rune_frames = [r for r in unique if r['target'].get('rune')]
        det_frames = [r for r in unique if any(
            d.get('kind') == 1 and len(d.get('keypoints', [])) == 5
            for d in r.get('detections', []))]
        ready_frames = [r for r in rune_frames
                        if r['target']['rune'].get('motion_ready')]
        tracking_frames = [r for r in unique
                           if r['target'].get('tracking') in (2, 3)]
        records_by_time = {round(float(r['sim_time_s']), 4): r
                           for r in all_records}
        prediction_errors = []
        for rec in ready_frames:
            err = rune_prediction_error(rec, records_by_time)
            if err is not None:
                prediction_errors.append(err)
        if snapshot_path is None:
            snapshot_path = json.loads((log_dir / 'autoaim.json').read_text())
        raw_path, overlay_path = save_case_images(
            snapshot_path, output_root, case)
        metrics = {
            'case': case, 'mode': mode, 'rune_mode': rune_mode,
            'direction': direction, 'amplitude_radps': amplitude,
            'frequency_radps': frequency, 'phase_rad': phase,
            'dark_fixture': not bright_baseline,
            'unique_frames': len(unique),
            'rotor_velocity_rmse_radps': score.rmse(velocity_errors),
            'rotor_phase_rmse_rad': score.rmse(
                [abs(v) for v in phase_errors]),
            'rotor_phase_p95_rad': score.percentile(
                [abs(v) for v in phase_errors], .95),
            'rotor_phase_max_rad': (max(abs(v) for v in phase_errors)
                                    if phase_errors else None),
            'rune_detection_frames': len(det_frames),
            'rune_detection_rate': (len(det_frames) / len(unique)
                                    if unique else None),
            'rune_state_frames': len(rune_frames),
            'motion_ready_frames': len(ready_frames),
            'tracking_coverage': (len(tracking_frames) / len(unique)
                                  if unique else None),
            'valid_solutions': sum(1 for r in unique
                                   if r.get('solution', {}).get('status') == 1),
            'prediction_angle_p95_deg': score.percentile(
                prediction_errors, .95),
            'prediction_angle_mean_deg': (
                float(np.mean(prediction_errors))
                if prediction_errors else None),
            'prediction_error_samples': len(prediction_errors),
            'fit_rms_rad': (float(rune_frames[-1]['target']['rune'].get(
                'fit_rms_rad', 0.0)) if rune_frames else None),
            'raw_image': str(raw_path.relative_to(output_root)),
            'overlay_image': str(overlay_path.relative_to(output_root)),
            'wall_s': round(elapsed, 2), 'command': command,
        }
        results.append(metrics)
        print(f'[E3-Rune] {case}: det_rate='
              f'{metrics["rune_detection_rate"]} ready='
              f'{metrics["motion_ready_frames"]} '
              f'vel_rmse={metrics["rotor_velocity_rmse_radps"]:.5f} '
              f'pred95={metrics["prediction_angle_p95_deg"]}', flush=True)
    reports['rune'] = results
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
                        default=ROOT / f'run/experiments/{EXPERIMENT_ID}')
    parser.add_argument('--skip-maps', action='store_true')
    parser.add_argument('--only', default='maps,vehicle,outpost,rune')
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    for name in ('worlds', 'camera_raw', 'camera_overlay', 'scenes', 'logs',
                 'config'):
        (output / name).mkdir(parents=True, exist_ok=True)
    for relative in ('config/simulation/vision_rendered.yaml',
                     'config/simulation/autoaim.yaml',
                     'config/simulation/vision_cases.yaml',
                     'assets/simulation/reference/vision_anchors.yaml'):
        source = ROOT / relative
        target = output / 'config' / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
    only = set(part.strip() for part in args.only.split(',') if part.strip())
    reports = {}
    commands = {}
    started = time.monotonic()
    try:
        if 'maps' in only and not args.skip_maps:
            run_world_smoke(output, reports)
        if 'vehicle' in only:
            run_vehicle(output, reports)
        if 'outpost' in only:
            run_outpost(output, reports)
        if 'rune' in only:
            run_rune(output, reports)
    finally:
        # Always persist partial artifacts for inspection on failure.
        world_entries = reports.get('worlds', [])
        manifest = {
            'experiment_id': EXPERIMENT_ID,
            'generated_at': datetime.datetime.now().isoformat(),
            'git_head': git_value('rev-parse', 'HEAD'),
            'git_branch': git_value('branch', '--show-current'),
            'git_status_short': git_value('status', '--short').splitlines(),
            'binary': str(BINARY),
            'binary_sha256': hash_file(BINARY) if BINARY.exists() else '',
            'world_count': len(WORLD_ORDER),
            'world_cases': len(world_entries),
            'cases': {
                'worlds': [r['world'] + '_' + r['team'] for r in world_entries],
                'vehicle': [r['case'] for r in reports.get('vehicle', [])],
                'outpost': [r['case'] for r in reports.get('outpost', [])],
                'rune': [r['case'] for r in reports.get('rune', [])],
            },
            'artifacts': ['worlds/', 'camera_raw/', 'camera_overlay/',
                          'scenes/', 'logs/', 'metrics.json', 'report.md'],
            'wall_s': round(time.monotonic() - started, 2),
        }
        (output / 'manifest.json').write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False) + '\n')
        (output / 'metrics.json').write_text(
            json.dumps(reports, indent=2, ensure_ascii=False) + '\n')
        write_report(output, reports)
    print(f'E3 artifacts written to {output}')


def write_report(output, reports):
    lines = ['# 实验组 E3 赛场级视觉仿真闭环实验报告', '',
             f'> 产物目录：`run/experiments/{EXPERIMENT_ID}/`', '',
             '## E3-Map 全 13 地图红蓝双方渲染冒烟', '',
             '| 地图 | 阵营 | brightness_p99 | 像素标准差 | 黑屏 | 图像 |',
             '|---|---|---:|---:|---|---|']
    for row in reports.get('worlds', []):
        lines.append(
            f"| {row['world']} | {row['team']} | "
            f"{row['brightness_p99']:.2f} | {row['brightness_std']:.2f} | "
            f"{'YES' if row['black_screen'] else 'NO'} | "
            f"`{row['image']}` |")
    lines += ['', '## E3-Vehicle 红蓝敌车真实相机 + armor_v8 + vehicle_ekf',
              '', '| 用例 | 距离 m | 可见帧 | 召回率 | 颜色准确率 | '
              '数字/类别准确率 | 跟踪覆盖率 | PnP距离误差均值 m | '
              '视轴误差 P95 deg | overlaid |',
              '|---|---:|---:|---:|---:|---:|---:|---:|---:|---|']
    for row in reports.get('vehicle', []):
        def fmt(value, digits=3):
            return '—' if value is None else f'{value:.{digits}f}'
        lines.append(
            f"| {row['case']} | {row['distance_m']:.1f} | "
            f"{row['visible_frames']} | {fmt(row['recall'])} | "
            f"{fmt(row['color_accuracy'])} | "
            f"{fmt(row['number_class_accuracy'])} | "
            f"{fmt(row['tracking_coverage'])} | "
            f"{fmt(row['pnp_range_error_mean_m'], 4)} | "
            f"{fmt(row['boresight_error_p95_deg'], 2)} | "
            f"`{row['overlay_image']}` |")
    lines += ['', '## E3-Outpost 可旋转前哨站物理关节 + armor_v8 + outpost_ekf',
              '', '| 用例 | 高度模式 | 方向 | 关节角速度 RMSE rad/s | '
              '相位 RMSE rad | 相位误差 P95 rad | 观测面 | 高度 RMSE m | '
              '跟踪覆盖率 | 有效解算帧 | overlaid |',
              '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|']
    for row in reports.get('outpost', []):
        def fmt(value, digits=4):
            return '—' if value is None else f'{value:.{digits}f}'
        lines.append(
            f"| {row['case']} | {row['height_mode']} | {row['direction']} | "
            f"{fmt(row['rotor_velocity_rmse_radps'], 6)} | "
            f"{fmt(row.get('rotor_phase_rmse_rad'))} | "
            f"{fmt(row['rotor_phase_p95_rad'])} | "
            f"{row['observed_faces']} | {fmt(row['height_rmse_m'])} | "
            f"{fmt(row['tracking_coverage'])} | "
            f"{row['valid_solutions']} | `{row['overlay_image']}` |")
    lines += ['', '## E3-Rune 可旋转能量机关物理关节 + rune_v8 + '
              'rune_small/rune_large', '',
              '| 用例 | 模式 | 方向 | 角速度 RMSE rad/s | 相位 RMSE rad | '
              '相位误差 P95 rad | 5点检出率 | motion_ready 帧 | 跟踪覆盖率 | '
              '预测角误差 P95 deg | overlaid |',
              '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|']
    for row in reports.get('rune', []):
        def fmt(value, digits=4):
            return '—' if value is None else f'{value:.{digits}f}'
        lines.append(
            f"| {row['case']} | {row['mode']} | {row['direction']} | "
            f"{fmt(row['rotor_velocity_rmse_radps'], 6)} | "
            f"{fmt(row.get('rotor_phase_rmse_rad'))} | "
            f"{fmt(row['rotor_phase_p95_rad'])} | "
            f"{fmt(row['rune_detection_rate'])} | "
            f"{row['motion_ready_frames']} | {fmt(row['tracking_coverage'])} | "
            f"{fmt(row['prediction_angle_p95_deg'], 3)} | "
            f"`{row['overlay_image']}` |")
    lines += ['', '## 域差与说明', '',
              '- 装甲板灯条保持方案规定的自发光红 `1.0 0.035 0.025` 与自发光蓝 '
              '`0.025 0.18 1.0`；为匹配 armor_v8 在 Ogre2/sRGB 下的蓝色色域，'
              '蓝色材质的 ambient/diffuse 进行了渲染校正。',
              '- rune_v8 训练分布为暗背景真实赛场；亮背景空场基线与暗背景'
              '测试夹具的结果在 E3-Rune 表中如实对照记录。符叶采用同心圆靶环、'
              'LED 灯珠辐条与固定 R 标以贴近真实能量机关外观。',
              '- 所有评分均由独立世界真值（actor truth / 转子 link 世界位姿）'
              '投影与日志检测结果匹配得到，未使用检测框自评。', '']
    (output / 'report.md').write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
