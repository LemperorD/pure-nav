#!/usr/bin/env python3
"""Run the complete E2 GPU dynamic-obstacle paired experiment matrix.

Captures raw GPU lidar scans with physical ScenarioControl truth once per
scene, then replays the identical input through L0/C0/C1/R0/R1/R2 offline and
scores every variant with score_dynamic.py.
"""
import argparse
import csv
import datetime
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts/simulation'))
import score_dynamic  # noqa: E402
import scenario as scenario_module  # noqa: E402

EXPERIMENT_ID = 'e2_dynamic_obstacle_20261226'
VARIANTS = ['L0', 'C0', 'C1', 'R0', 'R1', 'R2']
DYNAMIC_SCENES = ['E2-B1', 'E2-B2', 'E2-B3']
STATIC_SCENES = ['E2-A2', 'E2-A3', 'E2-A4']

COMPARISON_COLUMNS = [
    'scene', 'variant', 'valid_frames', 'gpu_hit_target_frames', 'fpr_frame',
    'fp_frames', 'fp_unique_ids', 'visible_frames', 'visible_tp_frames',
    'recall', 'recall_including_stationary', 'matched_pairs',
    'position_rmse_xy_m', 'velocity_rmse_xy_mps', 'latency_p95_s',
    'stationary_visible_frames', 'stationary_output_frames',
    'stationary_detection_ratio', 'longest_fp_run_s', 'time_p50_ms',
    'time_p95_ms', 'time_p99_ms', 'candidates_created',
    'candidates_confirmed', 'candidates_suppressed',
]


def git_value(*args):
    try:
        return subprocess.check_output(['git', *args], cwd=ROOT,
                                       text=True).strip()
    except Exception:
        return ''


def copy_config_snapshot(output):
    config_dir = output / 'config'
    config_dir.mkdir(parents=True, exist_ok=True)
    for relative in ['navigation.yaml', 'perception/dynamic_tracker.yaml',
                     'perception/m_detector.yaml', 'simulation.yaml']:
        source = ROOT / 'config' / relative
        if source.exists():
            target = config_dir / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)


def run_capture(meta, output, timeout_s=420):
    scene_id = meta['id']
    raw_dir = output / 'raw' / scene_id
    raw_dir.mkdir(parents=True, exist_ok=True)
    capture_dir = raw_dir / 'capture'
    if capture_dir.exists():
        shutil.rmtree(capture_dir)
    command = [
        str(ROOT / 'bin/pure_nav_sim_navigation'),
        '--fast',
        '--config', str(output / 'scenes' / meta['config']),
        '--snapshot', str(raw_dir / 'navigation.json'),
        '--duration', str(meta['duration_s']),
        '--capture', str(capture_dir),
        '--capture-label', scene_id,
        '--capture-warmup', str(meta['warmup_s']),
        '--ego-pattern', meta['ego_pattern'],
        '--ego-speed', str(meta['ego_speed_mps']),
        '--spin-rate', str(meta['spin_rate_radps']),
    ]
    env = dict(os.environ)
    env.update({
        'GZ_PARTITION': f'pn_e2_{os.getpid()}_{scene_id}',
        'OMP_NUM_THREADS': '1',
        'OPENBLAS_NUM_THREADS': '1',
    })
    (raw_dir / 'command.json').write_text(json.dumps(command, indent=2) + '\n')
    started = time.monotonic()
    with (raw_dir / 'capture.stdout.log').open('w') as out, \
         (raw_dir / 'capture.stderr.log').open('w') as err:
        result = subprocess.run(command, cwd=ROOT, env=env, stdout=out,
                                stderr=err, timeout=timeout_s)
    elapsed = time.monotonic() - started
    if result.returncode != 0:
        raise RuntimeError(f'capture failed for {scene_id}: rc={result.returncode}')
    frames_file = capture_dir / 'frames.csv'
    if not frames_file.exists():
        raise RuntimeError(f'capture has no frames for {scene_id}')
    rows = score_dynamic.read_csv(frames_file)
    if not rows:
        raise RuntimeError(f'capture frames empty for {scene_id}')
    if any(int(float(r.get('gpu_source_sequence', '0'))) == 0 for r in rows):
        raise RuntimeError(f'capture {scene_id} contains non-GPU frames')
    manifest = json.loads((capture_dir / 'manifest.json').read_text())
    if not manifest.get('render_sensors'):
        raise RuntimeError(f'capture {scene_id} did not enable render_sensors')
    return {
        'frames': len(rows),
        'wall_s': round(elapsed, 2),
        'capture_dir': str(capture_dir),
        'gpu_sequences_unique': len({
            int(float(r['gpu_source_sequence'])) for r in rows}),
    }


def run_replay(scene_id, output, timeout_s=180):
    raw_dir = output / 'raw' / scene_id
    capture_dir = raw_dir / 'capture'
    replay_dir = output / 'replay' / scene_id
    if replay_dir.exists():
        shutil.rmtree(replay_dir)
    command = [
        str(ROOT / 'bin/tools/pure_nav_dynamic_replay'),
        '--capture', str(capture_dir),
        '--output', str(replay_dir),
        '--variants', ','.join(VARIANTS),
        '--tracker-config',
        str(ROOT / 'config/perception/dynamic_tracker.yaml'),
        '--m-detector-config',
        str(ROOT / 'config/perception/m_detector.yaml'),
    ]
    started = time.monotonic()
    result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True,
                            timeout=timeout_s)
    (raw_dir / 'replay.log').write_text(result.stdout + result.stderr)
    if result.returncode != 0:
        raise RuntimeError(f'replay failed for {scene_id}: {result.stderr[-500:]}')
    return {'replay_dir': str(replay_dir),
            'wall_s': round(time.monotonic() - started, 2)}


def score_scene(scene_id, meta, output):
    capture = output / 'raw' / scene_id / 'capture'
    replay = output / 'replay' / scene_id
    dynamic_target = ('dynamic_infantry' if meta['expected_dynamic'] else None)
    observe_target = ('dynamic_infantry'
                      if meta['target_model'] is not None else None)
    result = score_dynamic.score_scene(
        capture, replay, dynamic_target=dynamic_target,
        observe_target=observe_target, min_hit_points=10,
        moving_speed_threshold=0.15, variants=VARIANTS)
    result['scene'] = scene_id
    result['scenario_meta'] = meta
    metrics_dir = output / 'metrics_by_scene'
    metrics_dir.mkdir(parents=True, exist_ok=True)
    (metrics_dir / f'{scene_id}.json').write_text(
        json.dumps(result, indent=2) + '\n')
    score_dynamic.write_outputs(result,
                               output_json=str(metrics_dir / f'{scene_id}.json'),
                               output_csv=str(metrics_dir / f'{scene_id}.csv'))
    return result


def weighted_rmse(values):
    pairs = [(count, rmse) for count, rmse in values
             if count and rmse is not None]
    total = sum(count for count, _ in pairs)
    if not total:
        return None
    return math_sqrt(sum(count * rmse * rmse for count, rmse in pairs) / total)


def math_sqrt(value):
    return value ** 0.5


def aggregate_results(scene_results, output):
    aggregate = {}
    for variant in VARIANTS:
        static_valid = static_fp = static_fp_ids = 0
        static_longest = 0.0
        static_scene_fpr = []
        dynamic_valid = dynamic_hit = 0
        dynamic_visible = dynamic_visible_all = 0
        dynamic_tp = dynamic_tp_all = 0
        dynamic_matched = 0
        pos_pairs = []
        vel_pairs = []
        latencies = []
        times = []
        stationary_visible = stationary_output = 0
        suppressed = 0
        candidates_confirmed = 0
        all_valid = all_fp = 0
        for scene_id, result in scene_results.items():
            row = result['variants'].get(variant)
            if row is None:
                continue
            times.extend(row.get('time_values_ms', []))
            suppressed += int(row.get('candidates_suppressed') or 0)
            candidates_confirmed += int(row.get('candidates_confirmed') or 0)
            all_valid += int(row['valid_frames'])
            all_fp += int(row['fp_frames'])
            if scene_id in STATIC_SCENES:
                static_valid += int(row['valid_frames'])
                static_fp += int(row['fp_frames'])
                static_fp_ids += int(row['fp_unique_ids'])
                static_longest = max(static_longest,
                                     float(row['longest_fp_run_s']))
                static_scene_fpr.append(float(row['fpr_frame']))
            else:
                dynamic_valid += int(row['valid_frames'])
                dynamic_hit += int(row['gpu_hit_target_frames'])
                dynamic_visible += int(row['visible_frames'])
                dynamic_tp += int(row['visible_tp_frames'])
                dynamic_visible_all += int(row['visible_all_frames'])
                dynamic_tp_all += int(row['visible_all_tp_frames'])
                dynamic_matched += int(row['matched_pairs'])
                pos_pairs.append((int(row['matched_pairs']),
                                  row['position_rmse_xy_m']))
                vel_pairs.append((int(row['matched_pairs']),
                                  row['velocity_rmse_xy_mps']))
                latencies.extend(row.get('latency_values_s', []))
                stationary_visible += int(row['stationary_visible_frames'])
                stationary_output += int(row['stationary_output_frames'])
        aggregate[variant] = {
            'variants': variant,
            'static_valid_frames': static_valid,
            'static_fp_frames': static_fp,
            'static_fpr_frame': (static_fp / static_valid
                                 if static_valid else None),
            'static_fp_unique_ids': static_fp_ids,
            'static_max_scene_fpr': max(static_scene_fpr)
            if static_scene_fpr else None,
            'static_longest_fp_run_s': static_longest,
            'dynamic_valid_frames': dynamic_valid,
            'dynamic_gpu_hit_target_frames': dynamic_hit,
            'dynamic_visible_frames': dynamic_visible,
            'dynamic_visible_tp_frames': dynamic_tp,
            'recall': (dynamic_tp / dynamic_visible
                       if dynamic_visible else None),
            'recall_including_stationary': (
                dynamic_tp_all / dynamic_visible_all
                if dynamic_visible_all else None),
            'matched_pairs': dynamic_matched,
            'position_rmse_xy_m': weighted_rmse(pos_pairs),
            'velocity_rmse_xy_mps': weighted_rmse(vel_pairs),
            'latency_p95_s': score_dynamic.percentile(latencies, 0.95),
            'latency_samples': len(latencies),
            'stationary_visible_frames': stationary_visible,
            'stationary_output_frames': stationary_output,
            'stationary_detection_ratio': (
                stationary_output / stationary_visible
                if stationary_visible else None),
            'all_fpr_frame': (all_fp / all_valid if all_valid else None),
            'time_p50_ms': score_dynamic.percentile(times, 0.50),
            'time_p95_ms': score_dynamic.percentile(times, 0.95),
            'time_p99_ms': score_dynamic.percentile(times, 0.99),
            'time_mean_ms': (sum(times) / len(times)) if times else None,
            'candidates_confirmed': candidates_confirmed,
            'candidates_suppressed': suppressed,
        }
    return aggregate


def write_comparison(scene_results, aggregate, output):
    with (output / 'comparison.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=COMPARISON_COLUMNS)
        writer.writeheader()
        for scene_id, result in scene_results.items():
            for variant in VARIANTS:
                row = result['variants'].get(variant)
                if row is None:
                    continue
                full = {'scene': scene_id, 'variant': variant, **row}
                writer.writerow({key: full.get(key)
                                 for key in COMPARISON_COLUMNS})
        for variant in VARIANTS:
            agg = aggregate[variant]
            row = {
                'scene': 'ALL',
                'variant': variant,
                'valid_frames': (agg['static_valid_frames']
                                 + agg['dynamic_valid_frames']),
                'gpu_hit_target_frames':
                    agg['dynamic_gpu_hit_target_frames'],
                'fpr_frame': agg['all_fpr_frame'],
                'fp_unique_ids': agg['static_fp_unique_ids'],
                'visible_frames': agg['dynamic_visible_frames'],
                'visible_tp_frames': agg['dynamic_visible_tp_frames'],
                'recall': agg['recall'],
                'recall_including_stationary':
                    agg['recall_including_stationary'],
                'matched_pairs': agg['matched_pairs'],
                'position_rmse_xy_m': agg['position_rmse_xy_m'],
                'velocity_rmse_xy_mps': agg['velocity_rmse_xy_mps'],
                'latency_p95_s': agg['latency_p95_s'],
                'stationary_visible_frames':
                    agg['stationary_visible_frames'],
                'stationary_output_frames':
                    agg['stationary_output_frames'],
                'stationary_detection_ratio':
                    agg['stationary_detection_ratio'],
                'longest_fp_run_s': agg['static_longest_fp_run_s'],
                'time_p50_ms': agg['time_p50_ms'],
                'time_p95_ms': agg['time_p95_ms'],
                'time_p99_ms': agg['time_p99_ms'],
                'candidates_confirmed': agg['candidates_confirmed'],
                'candidates_suppressed': agg['candidates_suppressed'],
            }
            writer.writerow({key: row.get(key)
                             for key in COMPARISON_COLUMNS})


def fmt(value, digits=3):
    if value is None:
        return '—'
    if isinstance(value, float):
        return f'{value:.{digits}f}'
    return str(value)


def write_report(output, manifest, scene_results, aggregate):
    lines = []
    lines.append('# E2 动态障碍物静态误检消融 & GPU 雷达近距回波诊断报告')
    lines.append('')
    lines.append(f'- 实验日期：{manifest["date"]}')
    lines.append(f'- 代码版本：`{manifest["git"]["head"]}`'
                 f'（工作区变更 {len(manifest["git"]["status_lines"])} 项，'
                 '未提交）')
    lines.append(f'- GPU：{manifest.get("gpu", "unknown")}')
    lines.append('- 统一条件：`step_size_s=0.001`，`render_sensors=true`，'
                 '`lidar_link=front_mid360`，真实 `mujoco_sentry_robot` 自车 + '
                 '真实 `pb2025_infantry_robot` 动态目标（无传感器、保留完整几何）。')
    lines.append('- 配对输入：每场景只采集一次原始 GPU 雷达扫描，六组算法'
                 '（L0/C0/C1/R0/R1/R2）在同一份输入流上离线重放。')
    lines.append('')
    lines.append('## 1. GPU 雷达命中目标验证')
    lines.append('')
    lines.append('| 场景 | 采集帧 | 唯一 GPU 序列 | 有效评分帧 | 评分窗 GPU 命中目标帧 | 全段命中帧 | 目标模型 |')
    lines.append('|---|---:|---:|---:|---:|---:|---|')
    for scene_id, result in scene_results.items():
        meta = result['scenario_meta']
        cap = manifest['captures'].get(scene_id, {})
        lines.append(
            f'| {scene_id} | {cap.get("frames", "—")} | '
            f'{cap.get("gpu_sequences_unique", "—")} | '
            f'{result["scored_frames"]} | '
            f'{result["variants"]["R0"]["gpu_hit_target_frames"]} | '
            f'{result["gpu_hit_target_frames_total"]} | '
            f'{meta.get("target_model") or "无目标"} |')
    lines.append('')
    lines.append('## 2. 6 组算法 × 6 场景配对指标')
    lines.append('')
    lines.append('| 场景 | 算法 | 有效帧 | GPU命中 | FPR_frame | FP ID | Recall | 位置RMSE/m | 速度RMSE/(m/s) | 延迟P95/s | 耗时P50/95 ms |')
    lines.append('|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|')
    for scene_id, result in scene_results.items():
        for variant in VARIANTS:
            row = result['variants'].get(variant)
            if row is None:
                continue
            lines.append(
                f'| {scene_id} | {variant} | {row["valid_frames"]} | '
                f'{row["gpu_hit_target_frames"]} | '
                f'{fmt(row["fpr_frame"], 4)} | {row["fp_unique_ids"]} | '
                f'{fmt(row["recall"], 3)} | '
                f'{fmt(row["position_rmse_xy_m"], 3)} | '
                f'{fmt(row["velocity_rmse_xy_mps"], 3)} | '
                f'{fmt(row["latency_p95_s"], 3)} | '
                f'{fmt(row["time_p50_ms"], 3)}/{fmt(row["time_p95_ms"], 3)} |')
    lines.append('')
    lines.append('## 3. 配对汇总')
    lines.append('')
    lines.append('| 算法 | 静态FPR | 静态FP ID | 动态Recall | 含静止帧Recall | 位置RMSE/m | 速度RMSE/(m/s) | 延迟P95/s | 耗时P50/95 ms | 候选确认/抑制 |')
    lines.append('|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|')
    for variant in VARIANTS:
        agg = aggregate[variant]
        lines.append(
            f'| {variant} | {fmt(agg["static_fpr_frame"], 4)} | '
            f'{agg["static_fp_unique_ids"]} | {fmt(agg["recall"], 3)} | '
            f'{fmt(agg["recall_including_stationary"], 3)} | '
            f'{fmt(agg["position_rmse_xy_m"], 3)} | '
            f'{fmt(agg["velocity_rmse_xy_mps"], 3)} | '
            f'{fmt(agg["latency_p95_s"], 3)} | '
            f'{fmt(agg["time_p50_ms"], 3)}/{fmt(agg["time_p95_ms"], 3)} | '
            f'{agg["candidates_confirmed"]}/{agg["candidates_suppressed"]} |')
    lines.append('')
    lines.append('## 4. E2-C 近距回波定位结论')
    lines.append('')
    diag_path = output / 'e2c_diagnosis.json'
    if diag_path.exists():
        diag = json.loads(diag_path.read_text())
        lines.append(diag.get('report_markdown', ''))
    else:
        lines.append('（见 e2c_diagnosis.json / 独立测量记录）')
    lines.append('')
    lines.append('## 5. 默认配置选择与依据')
    lines.append('')
    lines.append(manifest.get('selection_rationale', '（待填写）'))
    lines.append('')
    lines.append('## 6. 验收门槛核对')
    lines.append('')
    lines.append(manifest.get('acceptance_markdown', '（待填写）'))
    (output / 'report.md').write_text('\n'.join(lines) + '\n')


def main():
    parser = argparse.ArgumentParser(description='Run E2 dynamic experiments')
    parser.add_argument('--output', default=str(
        ROOT / f'run/experiments/{EXPERIMENT_ID}'))
    parser.add_argument('--scenarios', default=','.join(
        ['E2-A2', 'E2-A3', 'E2-A4', 'E2-B1', 'E2-B2', 'E2-B3']))
    parser.add_argument('--reuse-capture', action='store_true')
    parser.add_argument('--reuse-replay', action='store_true')
    parser.add_argument('--report-only', action='store_true')
    args = parser.parse_args()
    output = Path(args.output)
    if not output.is_absolute():
        output = ROOT / output
    output.mkdir(parents=True, exist_ok=True)
    scene_ids = [name.strip() for name in args.scenarios.split(',') if name.strip()]
    copy_config_snapshot(output)
    scenes_dir = output / 'scenes'
    scenes_dir.mkdir(parents=True, exist_ok=True)
    metas = {}
    for scene_id in scene_ids:
        metas[scene_id] = scenario_module.generate(scene_id, scenes_dir)

    manifest = {
        'experiment_id': EXPERIMENT_ID,
        'date': datetime.datetime.now().isoformat(timespec='seconds'),
        'output': str(output),
        'scenarios': {k: metas[k] for k in scene_ids},
        'variants': {
            'L0': 'legacy 2-frame confirmation, no MDetector',
            'C0': 'current 3-frame velocity-consistent confirmation, no MDetector',
            'C1': 'current + MDetector',
            'R0': 'window LS regression + displacement + direction consistency',
            'R1': 'R0 + MDetector',
            'R2': 'R0 + historical stable static voxel support suppression',
        },
        'git': {
            'head': git_value('rev-parse', 'HEAD'),
            'branch': git_value('rev-parse', '--abbrev-ref', 'HEAD'),
            'status_lines': git_value('status', '--short').splitlines(),
        },
        'captures': {},
    }
    try:
        manifest['gpu'] = subprocess.check_output(
            ['nvidia-smi', '--query-gpu=name,driver_version,memory.total',
             '--format=csv,noheader'], text=True, timeout=10).strip()
    except Exception:
        manifest['gpu'] = 'unknown'
    (output / 'git_state.txt').write_text(
        f"branch={manifest['git']['branch']}\nhead={manifest['git']['head']}\n"
        + '\n'.join(manifest['git']['status_lines']) + '\n')

    if args.report_only:
        for scene_id in scene_ids:
            frames_file = output / 'raw' / scene_id / 'capture' / 'frames.csv'
            if frames_file.exists():
                rows = score_dynamic.read_csv(frames_file)
                manifest['captures'][scene_id] = {
                    'frames': len(rows),
                    'gpu_sequences_unique': len({
                        int(float(r['gpu_source_sequence'])) for r in rows}),
                }
    if not args.report_only:
        for scene_id in scene_ids:
            meta = metas[scene_id]
            print(f'[{scene_id}] capture...', flush=True)
            if args.reuse_capture and (output / 'raw' / scene_id
                                       / 'capture' / 'frames.csv').exists():
                rows = score_dynamic.read_csv(
                    output / 'raw' / scene_id / 'capture' / 'frames.csv')
                manifest['captures'][scene_id] = {
                    'frames': len(rows),
                    'gpu_sequences_unique': len({
                        int(float(r['gpu_source_sequence'])) for r in rows}),
                }
            else:
                manifest['captures'][scene_id] = run_capture(meta, output)
            print(f'[{scene_id}] capture done: '
                  f'{manifest["captures"][scene_id]}', flush=True)
            print(f'[{scene_id}] replay...', flush=True)
            if not (args.reuse_replay
                    and (output / 'replay' / scene_id / 'summary.json').exists()):
                run_replay(scene_id, output)
            print(f'[{scene_id}] replay done', flush=True)
    scene_results = {}
    for scene_id in scene_ids:
        print(f'[{scene_id}] score...', flush=True)
        scene_results[scene_id] = score_scene(scene_id, metas[scene_id],
                                              output)
    aggregate = aggregate_results(scene_results, output)
    metrics = {
        'experiment_id': EXPERIMENT_ID,
        'date': manifest['date'],
        'scenarios': scene_results,
        'aggregate': aggregate,
    }
    (output / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
    write_comparison(scene_results, aggregate, output)
    # Preserve any manually curated selection/acceptance rationale/report files.
    rationale_path = output / 'selection_notes.json'
    if rationale_path.exists():
        notes = json.loads(rationale_path.read_text())
        manifest.update(notes)
    write_report(output, manifest, scene_results, aggregate)
    # Save manifest last so it includes capture/selection metadata.
    (output / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(f'experiment written to {output}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
