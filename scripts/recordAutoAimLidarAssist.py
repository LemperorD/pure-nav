#!/usr/bin/env python3
"""Record visual-only and lidar-assisted autoaim under one visual dropout."""

import argparse
import base64
from datetime import date
import io
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time

import yaml
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
NAV_CONFIG = ROOT / "config/simulation.yaml"
VISUAL_CONFIG = ROOT / "config/simulation/autoaim_visual.yaml"
LIDAR_CONFIG = ROOT / "config/simulation/autoaim_lidar.yaml"
FPS = 20
WIDTH, HEIGHT = 1280, 720


def merge_config(base, overlay):
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge_config(base[key], value)
        else:
            base[key] = value
    return base


def load_config(path):
    """Read the same same-directory extends chain as the C++ config loader."""
    data = yaml.safe_load(path.read_text()) or {}
    parent = data.pop("extends", None)
    if parent is None:
        return data
    return merge_config(load_config(path.parent / parent), data)


COLORS = {
    "background": "#101e2b",
    "panel": "#132838",
    "grid": "#2b4254",
    "text": "#d7e6ef",
    "muted": "#8da8b8",
    "visual": "#ffad55",
    "lidar": "#45e0c4",
    "dropout": "#a95c4b",
    "target": "#ffe27a",
    "detection": "#50ff9c",
}


def load_font(size):
    try:
        path = subprocess.check_output(
            ["fc-match", "-f", "%{file}", "Noto Sans CJK SC"], text=True
        ).strip()
        return ImageFont.truetype(path, size)
    except Exception:
        return ImageFont.load_default()


FONT_14 = load_font(14)
FONT_16 = load_font(16)
FONT_18 = load_font(18)
FONT_22 = load_font(22)


def run_mode(config_path, duration, label):
    with tempfile.TemporaryDirectory(prefix=f"pure-nav-aim-{label}-") as directory:
        directory = Path(directory)
        snapshot = directory / "autoaim.json"
        navigation = directory / "navigation.json"
        log = directory / "simulation.log"
        env = dict(os.environ, GZ_PARTITION=f"pure_nav_aim_{label}_{os.getpid()}")
        command = [
            str(ROOT / "bin/pure_nav_sim_navigation"),
            "--config",
            str(NAV_CONFIG),
            "--autoaim-config",
            str(config_path),
            "--autoaim-snapshot",
            str(snapshot),
            "--snapshot",
            str(navigation),
            "--duration",
            str(duration),
        ]
        with log.open("w+") as stream:
            process = subprocess.Popen(
                command, cwd=ROOT, stdout=stream, stderr=stream, env=env, text=True
            )
            frames = []
            seen = None
            deadline = time.monotonic() + duration + 20
            while process.poll() is None:
                if time.monotonic() > deadline:
                    process.kill()
                    raise RuntimeError(f"{label}: simulation timeout")
                try:
                    data = json.loads(snapshot.read_text())
                except (FileNotFoundError, json.JSONDecodeError):
                    time.sleep(0.004)
                    continue
                oracle = data.get("oracle") or {}
                if oracle.get("time_s", -1) >= 0:
                    key = (data.get("image", {}).get("sequence"), oracle["time_s"])
                    if key != seen:
                        seen = key
                        frames.append(data)
                time.sleep(0.004)
            process.wait(timeout=5)
            stream.seek(0)
            output = stream.read()
        if process.returncode:
            raise RuntimeError(
                f"{label}: simulation failed ({process.returncode})\n"
                + output[-3000:]
            )
        summary_line = next(
            (line for line in reversed(output.splitlines()) if line.startswith('{"steps":')),
            None,
        )
        if summary_line is None:
            raise RuntimeError(f"{label}: missing simulation summary")
        summary = json.loads(summary_line)
        if not frames:
            raise RuntimeError(f"{label}: no autoaim frames captured")
        print(
            f"{label}: {len(frames)} frames, {summary.get('autoaim_valid_solutions')} "
            f"valid solutions, final error {summary.get('autoaim_angular_error_rad')}",
            flush=True,
        )
        return frames, summary


def tracking_counts(frames):
    names = ["lost", "acquiring", "tracking", "predicting"]
    counts = {name: 0 for name in names}
    for frame in frames:
        index = int(frame.get("prediction", {}).get("tracking", 0))
        if 0 <= index < len(names):
            counts[names[index]] += 1
    return counts


def summarize(frames, dropout_start, dropout_duration):
    def filter_window(start, end):
        return [
            frame
            for frame in frames
            if start <= frame["oracle"]["time_s"] < end
        ]

    def stats(group):
        errors = [frame["oracle"].get("angular_error_rad", -1) for frame in group]
        errors = [value for value in errors if value >= 0]
        if not group:
            return {
                "frames": 0,
                "valid_frames": 0,
                "detected_frames": 0,
                "lidar_assisted_frames": 0,
                "lidar_obstacle_frames": 0,
                "mean_error_rad": None,
                "max_error_rad": None,
                "tracking": tracking_counts([]),
            }
        return {
            "frames": len(group),
            "valid_frames": sum(
                frame["solution"]["status"] == 1 for frame in group
            ),
            "detected_frames": sum(
                len(frame.get("detections", [])) > 0 for frame in group
            ),
            "lidar_assisted_frames": sum(
                bool(frame.get("prediction", {}).get("lidar_assisted")) for frame in group
            ),
            "lidar_obstacle_frames": sum(
                bool(frame.get("lidar_obstacles")) for frame in group
            ),
            "mean_error_rad": sum(errors) / len(errors) if errors else None,
            "max_error_rad": max(errors) if errors else None,
            "tracking": tracking_counts(group),
        }

    overall = stats(frames)
    dropout = stats(
        filter_window(dropout_start, dropout_start + dropout_duration)
    )
    after = stats(
        [
            frame
            for frame in frames
            if frame["oracle"]["time_s"] >= dropout_start + dropout_duration
        ]
    )
    return {"overall": overall, "dropout": dropout, "after_dropout": after}


def decode_image(frame):
    data = frame["image"]["data_url"]
    raw = base64.b64decode(data.split(",", 1)[1])
    return Image.open(io.BytesIO(raw)).convert("RGB")


def nearest(frames, time_s):
    return min(frames, key=lambda frame: abs(frame["oracle"]["time_s"] - time_s))


def draw_panel(image, frame, title, dropout_window, lidar):
    # The virtual camera sees a 27x11 px target plate at 3 m. Crop the central
    # half so the plate, detection box and true-target marker are readable;
    # all quantities below are converted back to the original image scale.
    original_width, original_height = image.size
    zoom = 2
    crop_width, crop_height = original_width // zoom, original_height // zoom
    left = (original_width - crop_width) // 2
    top = (original_height - crop_height) // 2
    image = image.crop((left, top, left + crop_width, top + crop_height)).resize(
        (original_width, original_height), Image.Resampling.NEAREST)
    draw = ImageDraw.Draw(image)
    width, height = image.size
    draw.rectangle((0, 0, width - 1, 32), fill=COLORS["panel"])
    draw.text((10, 6), title, COLORS["lidar" if lidar else "visual"], FONT_18)
    draw.text((width - 10, 8), "黄圈: 目标真值   绿框: 视觉检测",
              COLORS["muted"], FONT_14, anchor="ra")
    draw.line((width // 2, 32, width // 2, height), fill="#3a4e5d", width=1)
    draw.line((0, height // 2, width, height // 2), fill="#3a4e5d", width=1)
    draw.ellipse((width // 2 - 4, height // 2 - 4, width // 2 + 4, height // 2 + 4),
                 outline="#f3f7fa", width=1)
    for detection in frame.get("detections", []):
        x, y, w, h = detection["box"]
        if all(math.isfinite(value) for value in (x, y, w, h)):
            x = (x - left) * zoom
            y = (y - top) * zoom
            draw.rectangle((x, y, x + w * zoom, y + h * zoom),
                           outline=COLORS["detection"], width=2)
    oracle = frame.get("oracle") or {}
    point = oracle.get("target_image_point")
    if point and all(math.isfinite(value) for value in point):
        x = (point[0] - left) * zoom
        y = (point[1] - top) * zoom
        if 0 <= x < width and 0 <= y < height:
            draw.ellipse((x - 8, y - 8, x + 8, y + 8),
                         outline=COLORS["target"], width=2)
            draw.line((x - 14, y, x + 14, y), fill=COLORS["target"], width=1)
            draw.line((x, y - 14, x, y + 14), fill=COLORS["target"], width=1)
    time_s = oracle.get("time_s", -1)
    start, finish = dropout_window
    if start <= time_s < finish:
        draw.rectangle((width // 2 - 112, 42, width // 2 + 112, 66),
                       fill="#5b2d28", outline=COLORS["dropout"])
        draw.text((width // 2, 54), "视觉遮挡 / visual dropout",
                  COLORS["text"], FONT_16, anchor="mm")
    return image


def curve_points(series, x0, y0, x1, y1, duration, y_max):
    return [
        (
            x0 + (time_s / max(duration, 1e-9)) * (x1 - x0),
            y1 - min(error, y_max) / y_max * (y1 - y0),
        )
        for time_s, error in series
    ]


def make_frame(time_s, base, fused, base_series, fused_series, summary,
               dropout_start, dropout_duration, duration):
    image = Image.new("RGB", (WIDTH, HEIGHT), COLORS["background"])
    left = draw_panel(decode_image(base), base, "纯视觉 / Visual only",
                      (dropout_start, dropout_start + dropout_duration), False)
    right = draw_panel(decode_image(fused), fused, "视觉 + 雷达辅助 / Vision + LiDAR",
                       (dropout_start, dropout_start + dropout_duration), True)
    image.paste(left, (0, 0))
    image.paste(right, (640, 0))
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 360, WIDTH, HEIGHT), fill=COLORS["background"])
    draw.text((26, 374), "云台角误差（真值）与视觉遮挡窗口",
              COLORS["text"], FONT_22)
    x0, y0, x1, y1 = 74, 424, 820, 684
    start_x = x0 + dropout_start / duration * (x1 - x0)
    end_x = x0 + (dropout_start + dropout_duration) / duration * (x1 - x0)
    draw.rectangle((start_x, y0, end_x, y1), fill="#2b2020")
    y_max = 0.12
    for tick in range(7):
        value = y_max * tick / 6
        y = y1 - value / y_max * (y1 - y0)
        draw.line((x0, y, x1, y), fill=COLORS["grid"], width=1)
        draw.text((x0 - 8, y), f"{math.degrees(value):.1f}°",
                  COLORS["muted"], FONT_16, anchor="ra")
    for second in range(int(duration) + 1):
        x = x0 + second / duration * (x1 - x0)
        draw.line((x, y0, x, y1), fill=COLORS["grid"], width=1)
        draw.text((x, y1 + 8), f"{second}s", COLORS["muted"], FONT_16, anchor="ma")
    draw.line((x0, y0, x0, y1), fill=COLORS["muted"], width=1)
    draw.line((x0, y1, x1, y1), fill=COLORS["muted"], width=1)
    draw.line((x0, y1, x1, y1), fill=COLORS["muted"], width=1)
    for series, color in ((base_series, COLORS["visual"]),
                          (fused_series, COLORS["lidar"])):
        points = curve_points(series, x0, y0, x1, y1, duration, y_max)
        if len(points) > 1:
            draw.line(points, fill=color, width=2)
    cursor_x = x0 + time_s / duration * (x1 - x0)
    draw.line((cursor_x, y0, cursor_x, y1), fill="#f5f9fc", width=1)
    draw.text((x0 + 8, y0 + 8), "橙色: 纯视觉    青色: 视觉+雷达",
              COLORS["text"], FONT_16)
    draw.rectangle((1070, 374, 1260, 386), fill=COLORS["dropout"])
    draw.text((1076, 388), "视觉遮挡窗口", COLORS["muted"], FONT_14)
    draw.rectangle((850, 386, 1260, 690), fill=COLORS["panel"])
    draw.text((866, 398), f"t = {time_s:5.2f} s", COLORS["text"], FONT_22)
    y = 438
    for label, frame, color in (("纯视觉", base, COLORS["visual"]),
                                ("视觉+雷达", fused, COLORS["lidar"])):
        pred = frame.get("prediction", {})
        status = frame.get("solution", {}).get("status", 0)
        state = ["丢失", "获取中", "跟踪中", "预测中"][min(max(pred.get("tracking", 0), 0), 3)]
        error = (frame.get("oracle") or {}).get("angular_error_rad", -1)
        draw.text((866, y), label, color, FONT_18)
        draw.text((1000, y), f"{state} / {'有效' if status == 1 else '无效'}",
                  COLORS["text"], FONT_16)
        draw.text((866, y + 24),
                  f"检测 {len(frame.get('detections', []))} · 雷达 {len(frame.get('lidar_obstacles', []))} · 辅助 {'是' if pred.get('lidar_assisted') else '否'}",
                  COLORS["muted"], FONT_14)
        draw.text((866, y + 44),
                  f"误差 {math.degrees(error):5.2f}°" if error >= 0 else "误差 —",
                  COLORS["text"], FONT_16)
        y += 82
    drop = summary["dropout"]
    draw.text((866, y + 6), "遮挡窗口统计", COLORS["text"], FONT_18)
    for label, key in (("纯视觉", "visual"), ("视觉+雷达", "lidar")):
        data = drop[key]["dropout"]
        text = (f"{label}: 有效 {data['valid_frames']}/{data['frames']} 帧, "
                f"平均误差 {math.degrees(data['mean_error_rad']) if data['mean_error_rad'] is not None else 0:.2f}°")
        draw.text((866, y + 34), text,
                  COLORS["visual" if key == "visual" else "lidar"], FONT_16)
        y += 28
    return image


def plot_series(frames):
    return [
        (frame["oracle"]["time_s"], frame["oracle"].get("angular_error_rad", 0))
        for frame in frames
        if frame["oracle"].get("angular_error_rad", -1) >= 0
    ]


def contact_sheet(base_frames, fused_frames, summary, dropout_start,
                  dropout_duration, duration, path):
    times = [dropout_start - .3, dropout_start + .25, dropout_start + .6,
             dropout_start + .95, dropout_start + dropout_duration + .25,
             dropout_start + dropout_duration + .6]
    cells = []
    for time_s in times:
        cells.append(
            make_frame(time_s, nearest(base_frames, time_s),
                       nearest(fused_frames, time_s),
                       plot_series(base_frames), plot_series(fused_frames),
                       summary, dropout_start, dropout_duration, duration)
        )
    columns = 2
    rows = math.ceil(len(cells) / columns)
    sheet = Image.new("RGB", (WIDTH * columns // 2, HEIGHT * rows // 2))
    for index, cell in enumerate(cells):
        cell = cell.resize((WIDTH // 2, HEIGHT // 2))
        sheet.paste(cell, ((index % columns) * WIDTH // 2,
                           (index // columns) * HEIGHT // 2))
    sheet.save(path, quality=90)


def record(output, results_path, work_dir):
    duration = 8.0
    base_config = load_config(VISUAL_CONFIG)
    fused_config = load_config(LIDAR_CONFIG)
    if (base_config.get("dropout_start_s") != fused_config.get("dropout_start_s")
            or base_config.get("dropout_duration_s")
            != fused_config.get("dropout_duration_s")):
        raise ValueError("baseline and lidar dropout windows differ")
    dropout_start = float(base_config["dropout_start_s"])
    dropout_duration = float(base_config["dropout_duration_s"])
    print("running baseline...", flush=True)
    base_frames, base_summary = run_mode(VISUAL_CONFIG, duration, "visual")
    print("running lidar assist...", flush=True)
    lidar_frames, lidar_summary = run_mode(LIDAR_CONFIG, duration, "lidar")
    base_stats = summarize(base_frames, dropout_start, dropout_duration)
    lidar_stats = summarize(lidar_frames, dropout_start, dropout_duration)
    results = {
        "date": date.today().isoformat(),
        "scenario": {
            "duration_s": duration,
            "dropout_start_s": dropout_start,
            "dropout_duration_s": dropout_duration,
            "target_offset_m": base_config["target_offset_m"],
            "lateral_amplitude_m": base_config["lateral_amplitude_m"],
            "vertical_amplitude_m": base_config["vertical_amplitude_m"],
            "period_s": base_config["period_s"],
            "lidar_noise_m": fused_config.get("lidar_noise_m"),
            "lidar_delay_s": fused_config.get("lidar_delay_s"),
            "visual_config": str(VISUAL_CONFIG.relative_to(ROOT)),
            "lidar_config": str(LIDAR_CONFIG.relative_to(ROOT)),
        },
        "base_summary": base_summary,
        "lidar_summary": lidar_summary,
        "visual_only": base_stats,
        "lidar_assisted": lidar_stats,
        "comparison": {
            "dropout_valid_frames": {
                "visual_only": base_stats["dropout"]["valid_frames"],
                "lidar_assisted": lidar_stats["dropout"]["valid_frames"],
            },
            "dropout_mean_error_rad": {
                "visual_only": base_stats["dropout"]["mean_error_rad"],
                "lidar_assisted": lidar_stats["dropout"]["mean_error_rad"],
            },
            "dropout_max_error_rad": {
                "visual_only": base_stats["dropout"]["max_error_rad"],
                "lidar_assisted": lidar_stats["dropout"]["max_error_rad"],
            },
            "overall_mean_error_rad": {
                "visual_only": base_stats["overall"]["mean_error_rad"],
                "lidar_assisted": lidar_stats["overall"]["mean_error_rad"],
            },
        },
    }
    results_path.parent.mkdir(parents=True, exist_ok=True)
    results_path.write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n")

    # per-frame CSV for inspection; inputs remain in run directory convention.
    csv_path = results_path.with_suffix(".csv")
    rows = []
    for mode, frames in (("visual_only", base_frames), ("lidar_assisted", lidar_frames)):
        for frame in frames:
            oracle = frame.get("oracle", {})
            prediction = frame.get("prediction", {})
            rows.append((
                mode, f"{oracle.get('time_s', -1):.3f}",
                len(frame.get("detections", [])),
                prediction.get("tracking", ""),
                prediction.get("lidar_assisted", False),
                len(frame.get("lidar_obstacles", [])),
                frame.get("solution", {}).get("status", ""),
                f"{oracle.get('angular_error_rad', -1):.6f}",
            ))
    csv_path.write_text(
        "mode,time_s,detections,tracking,lidar_assisted,lidar_obstacles,solution_status,angular_error_rad\n"
        + "\n".join(",".join(str(value) for value in row) for row in rows) + "\n"
    )

    base_series = plot_series(base_frames)
    lidar_series = plot_series(lidar_frames)
    panel_summary = {"dropout": {"visual": base_stats, "lidar": lidar_stats}}
    output.parent.mkdir(parents=True, exist_ok=True)
    temp_video = output.parent / (output.stem + ".tmp.mp4")
    command = [
        "ffmpeg", "-loglevel", "error", "-y",
        "-f", "rawvideo", "-pix_fmt", "rgb24",
        "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-",
        "-an", "-c:v", "libx264", "-crf", "18",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(temp_video),
    ]
    frames = int(duration * FPS)
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        for index in range(frames):
            time_s = index / FPS
            frame = make_frame(
                time_s, nearest(base_frames, time_s), nearest(lidar_frames, time_s),
                base_series, lidar_series, panel_summary, dropout_start,
                dropout_duration, duration,
            )
            encoder.stdin.write(frame.tobytes())
        encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError("ffmpeg failed")
    temp_video.replace(output)
    contact_sheet(base_frames, lidar_frames, panel_summary,
                  dropout_start, dropout_duration, duration,
                  output.with_name(output.stem + "_contact.jpg"))
    print(
        f"wrote {output} ({frames} frames), {results_path}, "
        f"{output.with_name(output.stem + '_contact.jpg')}",
        flush=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output", type=Path,
        default=ROOT / "assets/docs/simulation_render/20261217/autoaim_lidar_assist.mp4",
    )
    parser.add_argument("--results", type=Path)
    parser.add_argument("--work-dir", type=Path, default=ROOT / "run/autoaim_lidar_assist")
    args = parser.parse_args()
    args.results = args.results or args.output.with_suffix(".json")
    args.work_dir.mkdir(parents=True, exist_ok=True)
    record(args.output, args.results, args.work_dir)


if __name__ == "__main__":
    main()
