#!/usr/bin/env python3
"""Independent paired scorer for E2 GPU dynamic-obstacle experiments.

Matches tracker outputs against physical actor truth with one-to-one minimum
cost XY matching at <= 0.6 m. The scorer is independent from tracker internals
and never feeds truth into perception; truth is used only for scoring here.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import warnings

import numpy as np
warnings.filterwarnings('ignore', message='A NumPy version.*')

try:
    from scipy.optimize import linear_sum_assignment
except Exception:  # pragma: no cover - fallback for minimal environments
    linear_sum_assignment = None

MATCH_GATE_M = 0.6


def read_csv(path):
    with Path(path).open(newline='') as stream:
        return list(csv.DictReader(stream))


def load_capture(capture):
    capture = Path(capture)
    manifest = json.loads((capture / 'manifest.json').read_text())
    frames = read_csv(capture / 'frames.csv')
    truths = read_csv(capture / 'truth.csv')
    truth_by_frame = {}
    for row in truths:
        truth_by_frame.setdefault(int(row['frame_index']), []).append(row)
    for frame in frames:
        frame['index'] = int(frame['index'])
        frame['sim_time_s'] = float(frame['sim_time_s'])
        frame['point_count'] = int(frame['point_count'])
    frames.sort(key=lambda f: f['index'])
    return manifest, frames, truth_by_frame


def scan_points(capture, frame):
    path = Path(capture) / frame['scan_file']
    data = path.read_bytes()
    if len(data) < 4:
        return np.zeros((0, 3), dtype=np.float32)
    count = int(np.frombuffer(data, dtype='<u4', count=1, offset=0)[0])
    expected = 4 + 16 * count
    if len(data) != expected:
        raise ValueError(f'scan file size mismatch: {path}')
    values = np.frombuffer(data, dtype='<f4', offset=4).reshape(count, 4)
    return values[:, :3]


def count_target_points(points, truth_target, radius_m=0.55):
    if points.size == 0 or truth_target is None:
        return 0
    tx = float(truth_target['x'])
    ty = float(truth_target['y'])
    tz = float(truth_target['z'])
    dx = points[:, 0] - tx
    dy = points[:, 1] - ty
    planar = dx * dx + dy * dy <= radius_m * radius_m
    vertical = (points[:, 2] >= tz - 0.20) & (points[:, 2] <= tz + 0.70)
    return int(np.count_nonzero(planar & vertical))


def match_frame(obstacles, truths, gate=MATCH_GATE_M):
    """Return (matched_obstacle_indices, matched_pairs, fp_indices)."""
    matched_obstacles = set()
    pairs = []
    if obstacles and truths:
        cost = np.full((len(obstacles), len(truths)), 1e6, dtype=float)
        distances = np.zeros((len(obstacles), len(truths)), dtype=float)
        for oi, obs in enumerate(obstacles):
            for ti, truth in enumerate(truths):
                dx = float(obs['x']) - float(truth['x'])
                dy = float(obs['y']) - float(truth['y'])
                d = math.hypot(dx, dy)
                distances[oi, ti] = d
                if d <= gate:
                    cost[oi, ti] = d
        if linear_sum_assignment is not None:
            rows, cols = linear_sum_assignment(cost)
            for oi, ti in zip(rows, cols):
                if cost[oi, ti] <= gate:
                    matched_obstacles.add(int(oi))
                    pairs.append((int(oi), int(ti), distances[oi, ti]))
        else:  # greedy fallback
            candidates = sorted(
                (distances[oi, ti], oi, ti)
                for oi in range(len(obstacles))
                for ti in range(len(truths))
                if distances[oi, ti] <= gate)
            used_o, used_t = set(), set()
            for d, oi, ti in candidates:
                if oi in used_o or ti in used_t:
                    continue
                used_o.add(oi)
                used_t.add(ti)
                matched_obstacles.add(oi)
                pairs.append((oi, ti, d))
    fp_indices = [i for i in range(len(obstacles))
                  if i not in matched_obstacles]
    return matched_obstacles, pairs, fp_indices


def percentile(values, q):
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered), max(1, math.ceil(len(ordered) * q))) - 1
    return ordered[index]


def score_scene(capture, replay_dir, dynamic_target=None, observe_target=None,
                min_hit_points=10, moving_speed_threshold=0.15,
                variants=None):
    capture = Path(capture)
    replay_dir = Path(replay_dir)
    manifest, frames, truth_by_frame = load_capture(capture)
    summary = json.loads((replay_dir / 'summary.json').read_text())
    if variants is None:
        variants = list(summary.get('variants', {}).keys())
    warmup_s = float(manifest.get('warmup_s', 0.0))
    first_time = frames[0]['sim_time_s'] if frames else 0.0
    scored_frames = [f for f in frames
                     if f['sim_time_s'] - first_time >= warmup_s - 1e-9]
    if not scored_frames:
        scored_frames = frames
    observed_model = observe_target or dynamic_target
    # GPU hit visibility per frame, using only raw scan and independent truth.
    hit_by_frame = {}
    hit_points_by_frame = {}
    for frame in frames:
        truth_rows = truth_by_frame.get(frame['index'], [])
        observed = next((t for t in truth_rows
                         if observed_model and t['model_name'] == observed_model),
                        None)
        if observed is None:
            hit_by_frame[frame['index']] = False
            hit_points_by_frame[frame['index']] = 0
            continue
        points = scan_points(capture, frame)
        count = count_target_points(points, observed)
        hit_points_by_frame[frame['index']] = count
        hit_by_frame[frame['index']] = count >= min_hit_points

    dynamic_frames = []
    for frame in scored_frames:
        truths = [t for t in truth_by_frame.get(frame['index'], [])
                  if dynamic_target and t['model_name'] == dynamic_target]
        dynamic_frames.append((frame, truths))

    def target_speed(truth):
        return math.hypot(float(truth['vx']), float(truth['vy']))

    def frame_is_moving_visible(frame):
        if not dynamic_target or not hit_by_frame.get(frame['index'], False):
            return False
        truths = [t for t in truth_by_frame.get(frame['index'], [])
                  if t['model_name'] == dynamic_target]
        return any(target_speed(t) >= moving_speed_threshold for t in truths)

    results = {}
    variant_details = {}
    for variant in variants:
        jsonl_path = replay_dir / f'{variant}.jsonl'
        if not jsonl_path.exists():
            continue
        replay_frames = {}
        timing = []
        for line in jsonl_path.read_text().splitlines():
            if not line.strip():
                continue
            record = json.loads(line)
            replay_frames[int(record['frame_index'])] = record
            if 'time_ms' in record:
                timing.append(float(record['time_ms']))
        valid_frames = len(scored_frames)
        fp_frames = 0
        fp_ids = set()
        fp_times = []
        matched_pairs = 0
        pos_sq = []
        vel_sq = []
        visible_frames = 0
        visible_all_frames = 0
        visible_tp_frames = 0
        visible_all_tp_frames = 0
        stationary_frames = 0
        stationary_output_frames = 0
        matched_frame_ids = set()
        matched_truth_any = 0
        for frame, truths in dynamic_frames:
            record = replay_frames.get(frame['index'], {'obstacles': []})
            obstacles = record.get('obstacles', [])
            matched, pairs, fp = match_frame(obstacles, truths)
            if fp:
                fp_frames += 1
                fp_times.append(frame['sim_time_s'])
                for index in fp:
                    fp_ids.add(int(obstacles[index].get('track_id', 0)))
            if pairs:
                matched_frame_ids.add(frame['index'])
            for oi, ti, distance in pairs:
                matched_pairs += 1
                matched_truth_any += 1
                obs = obstacles[oi]
                truth = truths[ti]
                pos_sq.append(distance * distance)
                dvx = float(obs['vx']) - float(truth['vx'])
                dvy = float(obs['vy']) - float(truth['vy'])
                vel_sq.append(dvx * dvx + dvy * dvy)
            if dynamic_target and hit_by_frame.get(frame['index'], False):
                visible_all_frames += 1
                if pairs:
                    visible_all_tp_frames += 1
                if any(target_speed(t) >= moving_speed_threshold
                       for t in truths):
                    visible_frames += 1
                    if pairs:
                        visible_tp_frames += 1
                elif truths:
                    stationary_frames += 1
                    if pairs:
                        stationary_output_frames += 1
        # Longest continuous false-positive duration in scored window.
        longest_fp = 0.0
        run_start = None
        previous = None
        for time_s in fp_times:
            if run_start is None or (previous is not None
                                     and time_s - previous > 0.35):
                if run_start is not None and previous is not None:
                    longest_fp = max(longest_fp, previous - run_start)
                run_start = time_s
            previous = time_s
        if run_start is not None and previous is not None:
            longest_fp = max(longest_fp, previous - run_start)

        # First-detection latency measured over contiguous visible runs across
        # the whole capture (including warmup) so cold-start acquisition delay
        # is not hidden by the warmup interval.
        latencies = []
        if dynamic_target:
            visible_sequence = [f for f in frames
                                if hit_by_frame.get(f['index'], False)]
            visible_sequence = [
                f for f in visible_sequence
                if any(target_speed(t) >= moving_speed_threshold
                       for t in truth_by_frame.get(f['index'], [])
                       if t['model_name'] == dynamic_target)]
            runs = []
            for frame in visible_sequence:
                if (not runs
                        or frame['sim_time_s'] - runs[-1][-1]['sim_time_s']
                        > 0.45):
                    runs.append([frame])
                else:
                    runs[-1].append(frame)
            for run in runs:
                start_time = run[0]['sim_time_s']
                detected = None
                for frame in run:
                    record = replay_frames.get(frame['index'])
                    if record is None:
                        continue
                    truths = [t for t in truth_by_frame.get(frame['index'], [])
                              if t['model_name'] == dynamic_target]
                    _, pairs, _ = match_frame(record.get('obstacles', []),
                                              truths)
                    if pairs:
                        detected = frame['sim_time_s']
                        break
                if detected is not None:
                    latencies.append(detected - start_time)
        recall = (visible_tp_frames / visible_frames
                  if visible_frames > 0 else None)
        recall_all = (visible_all_tp_frames / visible_all_frames
                      if visible_all_frames > 0 else None)
        stationary_detect_ratio = (
            stationary_output_frames / stationary_frames
            if stationary_frames > 0 else None)
        pos_rmse = math.sqrt(sum(pos_sq) / len(pos_sq)) if pos_sq else None
        vel_rmse = math.sqrt(sum(vel_sq) / len(vel_sq)) if vel_sq else None
        result = {
            'variant': variant,
            'valid_frames': valid_frames,
            'gpu_hit_target_frames': sum(
                1 for f in scored_frames
                if hit_by_frame.get(f['index'], False)),
            'gpu_hit_target_frames_all': sum(
                1 for f in frames if hit_by_frame.get(f['index'], False)),
            'fpr_frame': fp_frames / valid_frames if valid_frames else 0.0,
            'fp_frames': fp_frames,
            'fp_unique_ids': len(fp_ids),
            'fp_unique_id_list': sorted(fp_ids),
            'longest_fp_run_s': longest_fp,
            'visible_frames': visible_frames,
            'visible_tp_frames': visible_tp_frames,
            'visible_all_frames': visible_all_frames,
            'visible_all_tp_frames': visible_all_tp_frames,
            'recall': recall,
            'recall_including_stationary': recall_all,
            'stationary_visible_frames': stationary_frames,
            'stationary_output_frames': stationary_output_frames,
            'stationary_detection_ratio': stationary_detect_ratio,
            'matched_pairs': matched_pairs,
            'position_rmse_xy_m': pos_rmse,
            'velocity_rmse_xy_mps': vel_rmse,
            'latency_values_s': latencies,
            'latency_p95_s': percentile(latencies, 0.95),
            'time_p50_ms': percentile(timing, 0.50),
            'time_p95_ms': percentile(timing, 0.95),
            'time_p99_ms': percentile(timing, 0.99),
            'time_mean_ms': (sum(timing) / len(timing)) if timing else None,
            'time_values_ms': timing,
            'candidates_created': summary['variants'][variant].get(
                'candidates_created'),
            'candidates_confirmed': summary['variants'][variant].get(
                'candidates_confirmed'),
            'candidates_suppressed': summary['variants'][variant].get(
                'candidates_suppressed'),
            'hit_points_min': min(
                (hit_points_by_frame.get(f['index'], 0)
                 for f in scored_frames), default=0) if observed_model else None,
            'hit_points_median': float(np.median([
                hit_points_by_frame.get(f['index'], 0)
                for f in scored_frames])) if observed_model and scored_frames else None,
        }
        results[variant] = result
        variant_details[variant] = result
    return {
        'scene': manifest.get('label'),
        'capture': str(capture),
        'replay': str(replay_dir),
        'manifest': manifest,
        'dynamic_target': dynamic_target,
        'observe_target': observe_target,
        'scored_frames': len(scored_frames),
        'first_frame_time_s': first_time,
        'warmup_s': warmup_s,
        'gpu_hit_target_frames_total': sum(
            1 for f in frames if hit_by_frame.get(f['index'], False)),
        'variants': results,
    }


def write_outputs(result, output_json=None, output_csv=None):
    if output_json:
        Path(output_json).write_text(json.dumps(result, indent=2) + '\n')
    if output_csv:
        columns = [
            'scene', 'variant', 'valid_frames', 'gpu_hit_target_frames',
            'fpr_frame', 'fp_unique_ids', 'visible_frames',
            'visible_tp_frames', 'recall', 'matched_pairs',
            'position_rmse_xy_m', 'velocity_rmse_xy_mps', 'latency_p95_s',
            'recall_including_stationary', 'stationary_visible_frames',
            'stationary_output_frames', 'stationary_detection_ratio',
            'longest_fp_run_s', 'time_p50_ms', 'time_p95_ms',
            'candidates_created', 'candidates_confirmed',
            'candidates_suppressed',
        ]
        with Path(output_csv).open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=columns)
            writer.writeheader()
            for variant, row in result['variants'].items():
                output = {'scene': result['scene'], **row}
                writer.writerow({key: output.get(key) for key in columns})


def main():
    parser = argparse.ArgumentParser(
        description='Score paired E2 dynamic obstacle replay results')
    parser.add_argument('--capture', required=True)
    parser.add_argument('--replay', required=True)
    parser.add_argument('--dynamic-target',
                        help='truth actor model expected to be tracked')
    parser.add_argument('--observe-target',
                        help='truth actor model used only for GPU hit stats')
    parser.add_argument('--min-hit-points', type=int, default=10)
    parser.add_argument('--moving-speed-threshold', type=float, default=0.15)
    parser.add_argument('--variants',
                        help='comma-separated replay variants to score')
    parser.add_argument('--scene', help='override scene id')
    parser.add_argument('--output', help='metrics JSON output path')
    parser.add_argument('--csv', help='per-variant CSV output path')
    args = parser.parse_args()
    variants = (args.variants.split(',') if args.variants else None)
    result = score_scene(args.capture, args.replay,
                         dynamic_target=args.dynamic_target,
                         observe_target=args.observe_target,
                         min_hit_points=args.min_hit_points,
                         moving_speed_threshold=args.moving_speed_threshold,
                         variants=variants)
    if args.scene:
        result['scene'] = args.scene
    if args.output or args.csv:
        write_outputs(result, args.output, args.csv)
        print(json.dumps({
            'scene': result['scene'],
            'scored_frames': result['scored_frames'],
            'variants': list(result['variants'].keys()),
        }))
    else:
        print(json.dumps(result, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
