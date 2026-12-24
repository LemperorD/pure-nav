#!/usr/bin/env python3
"""Render a top-down MP4 from a pure-nav simulation MCAP recording."""

import argparse
import base64
import bisect
import json
import math
import struct
import subprocess
import zlib
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[2]
MAGIC = bytes([0x89]) + b'MCAP0\r\n'
WIDTH, HEIGHT = 1440, 900
MAP_WIDTH = 1040
HUD_X = MAP_WIDTH + 28
PLAN_STATUS = ['不可用', '就绪', '到达', '不可达', '不安全']
TYPE_COLORS = {
    1: (42, 68, 86),    # flat
    2: (104, 88, 58),   # slope
    3: (120, 84, 54),   # step
    4: (112, 54, 54),   # drop-off
    5: (52, 40, 76),    # hole
    6: (38, 78, 82),    # passage
    7: (64, 74, 104),   # overhang
    8: (112, 108, 102), # obstacle
}


def parse_mcap(path):
    data = path.read_bytes()
    if data[:8] != MAGIC or data[-8:] != MAGIC:
        raise ValueError(f'bad MCAP magic: {path}')
    offset, channels, messages = 8, {}, []
    while offset + 9 <= len(data):
        opcode, length = struct.unpack_from('<BQ', data, offset)
        body = offset + 9
        if body + length > len(data):
            raise ValueError(f'truncated MCAP record: {path}')
        if opcode == 0x04:
            cursor = body
            channel_id, _schema_id = struct.unpack_from('<HH', data, cursor)
            cursor += 4
            topic_len = struct.unpack_from('<I', data, cursor)[0]
            cursor += 4
            topic = data[cursor:cursor + topic_len].decode()
            cursor += topic_len
            encoding_len = struct.unpack_from('<I', data, cursor)[0]
            cursor += 4
            encoding = data[cursor:cursor + encoding_len].decode()
            channels[channel_id] = (topic, encoding)
        elif opcode == 0x05:
            channel_id, _sequence, log_time = struct.unpack_from('<HIQ', data, body)
            topic, encoding = channels[channel_id]
            if encoding == 'json':
                messages.append((log_time, topic, data[body + 22:body + length]))
        elif opcode == 0x0F:
            crc = struct.unpack_from('<I', data, body)[0]
            if crc != zlib.crc32(data[:offset]) & 0xFFFFFFFF:
                raise ValueError(f'DataEnd CRC mismatch: {path}')
        elif opcode == 0x02:
            break
        offset = body + length
    messages.sort(key=lambda item: item[0])
    return messages


def load_topics(run_directory, wanted):
    messages = []
    for path in sorted((run_directory / 'bag').glob('*.mcap')):
        messages.extend(parse_mcap(path))
    by_topic = {}
    for stamp, topic, payload in messages:
        if topic not in wanted:
            continue
        try:
            decoded = json.loads(payload)
        except ValueError:
            continue
        by_topic.setdefault(topic, []).append((stamp, decoded))
    for entries in by_topic.values():
        entries.sort(key=lambda item: item[0])
    return by_topic


def decode_cloud(payload):
    raw = base64.b64decode(payload['data'])
    stride = int(payload['point_stride'])
    fields = payload['fields']
    dtype = np.dtype({
        'names': [field['name'] for field in fields],
        'formats': ['<f4'] * len(fields),
        'offsets': [int(field['offset']) for field in fields],
        'itemsize': stride,
    })
    if len(raw) % stride:
        raw = raw[:len(raw) - len(raw) % stride]
    return np.frombuffer(raw, dtype=dtype)


def yaw_from_quaternion(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy),
                      1.0 - 2.0 * (qy * qy + qz * qz))


def latest_before(entries, stamp):
    if not entries:
        return None
    times = [entry[0] for entry in entries]
    index = bisect.bisect_right(times, stamp) - 1
    return entries[index][1] if index >= 0 else None


def font(size, bold=False):
    candidates = [
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',
        '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
    ]
    for path in candidates:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(
                    path, size, index=2 if path.endswith('.ttc') else 0)
            except OSError:
                continue
    return ImageFont.load_default()


class View:
    def __init__(self, bounds, width, height, margin=30):
        x0, y0, x1, y1 = bounds
        self.x0, self.y0, self.x1, self.y1 = x0, y0, x1, y1
        self.width, self.height = width, height
        self.scale = min((width - 2 * margin) / max(x1 - x0, 1e-9),
                         (height - 2 * margin) / max(y1 - y0, 1e-9))
        self.cx = (x0 + x1) / 2
        self.cy = (y0 + y1) / 2

    def point(self, x, y):
        return (self.width / 2 + (x - self.cx) * self.scale,
                self.height / 2 - (y - self.cy) * self.scale)

    def pixels(self, value):
        return value * self.scale


def bounds_from(by_topic, map_meta=None, states=()):
    xs, ys = [], []
    for _stamp, state in states:
        xs.append(state['x'])
        ys.append(state['y'])
    goals = by_topic.get('/pn/goal', [])
    if goals:
        goal = goals[-1][1]
        xs.append(goal['target_x'])
        ys.append(goal['target_y'])
    for topic in ('/pn/global_route', '/pn/local_trajectory'):
        for _stamp, route in by_topic.get(topic, []):
            for point in route.get('waypoints', []):
                xs.append(point['x'])
                ys.append(point['y'])
    if map_meta is not None:
        image = Image.open(map_meta['_image'])
        width, height = image.size
        resolution = float(map_meta['resolution'])
        origin_x, origin_y, _yaw = map_meta['origin']
        map_bounds = (origin_x, origin_y,
                      origin_x + width * resolution,
                      origin_y + height * resolution)
    else:
        map_bounds = None
    if xs and ys:
        data_bounds = (min(xs), min(ys), max(xs), max(ys))
    else:
        data_bounds = None
    if map_bounds and data_bounds:
        bounds = (min(map_bounds[0], data_bounds[0]),
                  min(map_bounds[1], data_bounds[1]),
                  max(map_bounds[2], data_bounds[2]),
                  max(map_bounds[3], data_bounds[3]))
    elif map_bounds:
        bounds = map_bounds
    elif data_bounds:
        bounds = data_bounds
    else:
        bounds = (-4.0, -3.0, 4.0, 3.0)
    margin = 0.5
    return (bounds[0] - margin, bounds[1] - margin,
            bounds[2] + margin, bounds[3] + margin)


def draw_prior_map(base, view, map_meta):
    if map_meta is None:
        return
    yaw = float(map_meta['origin'][2])
    if abs(yaw) > 1e-9:
        raise ValueError('prior map yaw is not zero; renderer does not rotate maps')
    image = Image.open(map_meta['_image']).convert('L')
    array = np.asarray(image)
    mask = array < 100
    rgba = np.zeros((array.shape[0], array.shape[1], 4), dtype=np.uint8)
    rgba[mask] = (88, 128, 170, 125)
    overlay = Image.fromarray(rgba)
    width, height = image.size
    resolution = float(map_meta['resolution'])
    origin_x, origin_y, _ = map_meta['origin']
    left, top = view.point(origin_x, origin_y + height * resolution)
    right, bottom = view.point(origin_x + width * resolution, origin_y)
    target = (max(1, round(right - left)), max(1, round(bottom - top)))
    overlay = overlay.resize(target, Image.Resampling.NEAREST)
    base.alpha_composite(overlay, (round(left), round(top)))


def draw_surface(base, view, surface, resolution):
    if surface is None:
        return
    payload = surface
    cells = decode_cloud(payload)
    if not len(cells):
        return
    alpha = Image.new('RGBA', base.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(alpha)
    cell_px = max(1.0, view.pixels(resolution))
    for cell in cells:
        x, y = view.point(float(cell['x']), float(cell['y']))
        color = TYPE_COLORS.get(int(round(float(cell['intensity']))),
                                TYPE_COLORS[1])
        draw.rectangle((x - cell_px / 2, y - cell_px / 2,
                        x + cell_px / 2, y + cell_px / 2),
                       fill=(*color, 230))
    base.alpha_composite(alpha)


def draw_route(draw, view, route, color, width):
    if not route or route.get('status') not in (1, 2):
        return
    waypoints = route.get('waypoints') or []
    points = [view.point(point['x'], point['y']) for point in waypoints]
    if len(points) >= 2:
        draw.line(points, fill=color, width=width, joint='curve')
    for point in points[:1]:
        draw.ellipse((point[0] - 3, point[1] - 3,
                      point[0] + 3, point[1] + 3), fill=color)


def draw_obstacles(draw, view, obstacles):
    if not obstacles:
        return
    for obstacle in obstacles.get('obstacles', []):
        x, y = view.point(obstacle['x'], obstacle['y'])
        radius = max(3, view.pixels(float(obstacle['radius_m'])))
        color = '#ff7b6e' if obstacle.get('confirmed') else '#d6a45f'
        draw.ellipse((x - radius, y - radius, x + radius, y + radius),
                     outline=color, width=2)
        if abs(obstacle.get('vx', 0)) + abs(obstacle.get('vy', 0)) > 1e-3:
            draw.line((x, y, x + obstacle['vx'] * 0.8 * view.scale,
                       y - obstacle['vy'] * 0.8 * view.scale), fill=color, width=2)


def draw_vehicle(draw, view, state):
    x, y = view.point(state['x'], state['y'])
    yaw = yaw_from_quaternion(state['qx'], state['qy'], state['qz'], state['qw'])
    length, width = view.pixels(0.5), view.pixels(0.4)
    corners = [(-length / 2, -width / 2), (length / 2, -width / 2),
               (length / 2, width / 2), (-length / 2, width / 2)]
    points = []
    c, s = math.cos(yaw), math.sin(yaw)
    for px, py in corners:
        points.append((x + px * c - py * s, y - px * s - py * c))
    draw.polygon(points, fill='#54e2c1', outline='#dffaf4')
    draw.line((x, y, x + length * 0.9 * c, y - length * 0.9 * s),
              fill='#dffaf4', width=2)
    draw.ellipse((x - 2, y - 2, x + 2, y + 2), fill='#0c1722')


def draw_goal(draw, view, goal):
    if not goal:
        return
    x, y = view.point(goal['target_x'], goal['target_y'])
    draw.ellipse((x - 8, y - 8, x + 8, y + 8), outline='#ffb857', width=3)
    draw.line((x - 12, y, x + 12, y), fill='#ffb857', width=2)
    draw.line((x, y - 12, x, y + 12), fill='#ffb857', width=2)


def draw_hud(image, title, subtitle, state, report, history, video_duration):
    draw = ImageDraw.Draw(image)
    draw.rectangle((MAP_WIDTH, 0, WIDTH, HEIGHT), fill='#0d1b29')
    draw.line((MAP_WIDTH, 0, MAP_WIDTH, HEIGHT), fill='#284052', width=2)
    draw.text((HUD_X, 34), title, '#e9f3fb', font(26))
    draw.text((HUD_X, 72), subtitle, '#90aec3', font(17))
    draw.text((HUD_X, 122), f'{state["_time"]:05.2f} s',
              '#6cc7ff', font(46))
    if state.get('_arrived'):
        status, status_color = '已到达', '#54e2c1'
    elif state.get('speed_mps', 0) < 0.02:
        status, status_color = '停止 / 等待', '#d6a45f'
    else:
        status, status_color = '行驶中', '#6cc7ff'
    draw.text((HUD_X, 190), status, status_color, font(22))
    rows = [
        ('速度', f'{state.get("speed_mps", 0):.3f} m/s'),
        ('距目标', f'{state["_goal_distance"]:.3f} m'),
        ('累计路程', f'{state["_path_length"]:.3f} m'),
        ('全局 / 局部', f'{state["_global_status"]} / {state["_local_status"]}'),
        ('坐标系', 'Map = Odom = World'),
    ]
    y = 245
    for label, value in rows:
        draw.text((HUD_X, y), label, '#8ea9bd', font(16))
        draw.text((HUD_X + 122, y), value, '#e9f3fb', font(16))
        y += 34
    if report:
        draw.line((HUD_X, y + 12, WIDTH - 30, y + 12), fill='#284052', width=1)
        y += 28
        summary = [
            ('首次到达', f'{report.get("first_arrival_s", -1):.2f} s'
             if report.get('first_arrival_s', -1) >= 0 else '未到达'),
            ('终点误差', f'{report.get("goal_distance_m", 0):.3f} m'),
            ('路径长度', f'{report.get("path_length_m", 0):.3f} m'),
            ('局部 p95', f'{report.get("local_p95_ms", 0):.2f} ms'),
        ]
        for label, value in summary:
            draw.text((HUD_X, y), label, '#8ea9bd', font(15))
            draw.text((HUD_X + 122, y), value, '#d9e8f2', font(15))
            y += 29
    # Speed history plot.
    plot = (HUD_X, 670, WIDTH - 28, 810)
    draw.rounded_rectangle(plot, 8, '#102537')
    draw.text((plot[0] + 12, plot[1] + 10), '速度曲线 (m/s)', '#8ea9bd', font(14))
    if history and state['_time'] > 0:
        max_time = max(item[0] for item in history)
        max_speed = max(0.8, max(item[1] for item in history) * 1.1)
        left, top, right, bottom = plot[0] + 12, plot[1] + 34, plot[2] - 12, plot[3] - 10
        draw.line((left, bottom, right, bottom), '#345168', width=1)
        points = []
        for time_s, speed in history:
            x = left + (time_s / max(max_time, 1e-9)) * (right - left)
            y = bottom - (speed / max_speed) * (bottom - top)
            points.append((x, y))
        if len(points) > 1:
            draw.line(points, fill='#6cc7ff', width=2)
    # Timeline / arrival marker.
    if report:
        duration = max(float(video_duration or report.get('duration', state['_time'])),
                       state['_time'], 1e-9)
        arrival = report.get('first_arrival_s', -1)
        bar = (HUD_X, 840, WIDTH - 28, 854)
        draw.rounded_rectangle(bar, 7, '#172d3f')
        progress = bar[0] + (bar[2] - bar[0]) * min(1.0, state['_time'] / duration)
        draw.rectangle((bar[0], bar[1], progress, bar[3]), fill='#2c6f95')
        if arrival >= 0:
            fraction = min(1.0, arrival / duration)
            marker = bar[0] + (bar[2] - bar[0]) * fraction
            draw.line((marker, 832, marker, 862), fill='#ffb857', width=2)
        draw.text((HUD_X, 862), '到达时刻', '#8ea9bd', font(13))
    # Map legend.
    legend = [('#ffb857', '全局路线'), ('#45e0c4', '局部轨迹'),
              ('#ff7b6e', '动态障碍'), ('#54e2c1', '本车')]
    x = HUD_X
    for color, label in legend:
        draw.line((x, 620, x + 20, 620), fill=color, width=3)
        draw.text((x + 27, 612), label, '#8ea9bd', font(12))
        x += 88


def render(run_directory, map_path=None, title=None, subtitle=None,
           trim_after_arrival=2.0):
    wanted = {'/pn/state', '/pn/goal', '/pn/global_route',
              '/pn/local_trajectory', '/pn/dynamic_obstacles', '/pn/event',
              '/pn/surface', '/pn/terrain'}
    by_topic = load_topics(run_directory, wanted)
    states = by_topic.get('/pn/state', [])
    if not states:
        raise ValueError('no /pn/state messages found')
    report_path = run_directory / 'report.json'
    report = None
    if report_path.is_file():
        lines = report_path.read_text().strip().splitlines()
        if lines:
            report = json.loads(lines[-1])
    map_meta = None
    if map_path:
        map_meta = yaml.safe_load(Path(map_path).read_text())
        map_meta['_image'] = Path(map_path).parent / map_meta['image']
    goals = by_topic.get('/pn/goal', [])
    goal = goals[-1][1] if goals else None
    bounds = bounds_from(by_topic, map_meta, states)
    view = View(bounds, MAP_WIDTH, HEIGHT)
    base = Image.new('RGBA', (WIDTH, HEIGHT), '#08131f')
    draw = ImageDraw.Draw(base)
    draw.rectangle((0, 0, MAP_WIDTH, HEIGHT), fill='#0b1824')
    surfaces = by_topic.get('/pn/surface', [])
    terrain = by_topic.get('/pn/terrain', [])
    resolution = (float(terrain[-1][1].get('resolution_m', 0.2))
                  if terrain else 0.2)
    draw_surface(base, view, surfaces[-1][1] if surfaces else None, resolution)
    draw_prior_map(base, view, map_meta)
    draw.line((0, HEIGHT - 1, MAP_WIDTH, HEIGHT - 1), fill='#284052', width=1)
    base = base.convert('RGB')

    routes = by_topic.get('/pn/global_route', [])
    locals_ = by_topic.get('/pn/local_trajectory', [])
    obstacles = by_topic.get('/pn/dynamic_obstacles', [])
    events = by_topic.get('/pn/event', [])
    arrival_time = None
    for stamp, route in locals_:
        if route.get('status') == 2:
            arrival_time = stamp
            break
    if arrival_time is None:
        for stamp, event in events:
            if event.get('type') == 'arrived':
                arrival_time = stamp
                break
    first_stamp = states[0][0]
    first_time = (int(states[0][1]['stamp_ns']) / 1e9)
    state_times = [(int(state['stamp_ns']) / 1e9 - first_time) for _, state in states]
    end_time = state_times[-1]
    if arrival_time is not None:
        arrival_relative = (arrival_time - first_stamp) / 1e9
        end_time = min(end_time, arrival_relative + trim_after_arrival)
    history = []
    path_length = 0.0
    previous = None
    arrived = False
    for index, ((stamp, state), time_s) in enumerate(zip(states, state_times)):
        if time_s > end_time + 1e-9:
            break
        if previous is not None:
            path_length += math.hypot(state['x'] - previous['x'],
                                      state['y'] - previous['y'])
        previous = state
        speed = float(state.get('speed_mps', 0))
        history.append((time_s, speed))
        local = latest_before(locals_, stamp)
        global_route = latest_before(routes, stamp)
        obstacle = latest_before(obstacles, stamp)
        if local and local.get('status') == 2:
            arrived = True
        frame = base.copy()
        frame_draw = ImageDraw.Draw(frame)
        draw_goal(frame_draw, view, goal)
        draw_route(frame_draw, view, global_route, '#f0a35b', 4)
        draw_route(frame_draw, view, local, '#45e0c4', 3)
        draw_obstacles(frame_draw, view, obstacle)
        trail = [(view.point(entry['x'], entry['y']))
                 for _, entry in states[max(0, index - 300):index + 1]]
        if len(trail) > 1:
            frame_draw.line(trail, fill='#7bd6a6', width=2)
        draw_vehicle(frame_draw, view, state)
        if goal:
            goal_distance = math.hypot(state['x'] - goal['target_x'],
                                       state['y'] - goal['target_y'])
        else:
            goal_distance = 0.0
        state = dict(state, _time=time_s, _arrived=arrived,
                     _goal_distance=goal_distance, _path_length=path_length,
                     _global_status=PLAN_STATUS[
                         int(global_route.get('status', 0))]
                     if global_route else '不可用',
                     _local_status=PLAN_STATUS[int(local.get('status', 0))]
                     if local else '不可用')
        draw_hud(frame, title or 'PURE NAV · SIMULATION',
                 subtitle or '', state, report, history, end_time)
        yield frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='仿真运行目录（包含 bag/*.mcap 和 report.json）')
    parser.add_argument('--output', type=Path, required=True, help='输出 MP4')
    parser.add_argument('--map', type=Path, help='二维先验地图 YAML')
    parser.add_argument('--title', default='PURE NAV · SIMULATION')
    parser.add_argument('--subtitle', default='')
    parser.add_argument('--fps', type=int, default=20)
    args = parser.parse_args()
    output = args.output
    output.parent.mkdir(parents=True, exist_ok=True)
    poster = output.with_suffix('.jpg')
    command = ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo',
               '-pix_fmt', 'rgb24', '-s', f'{WIDTH}x{HEIGHT}', '-r', str(args.fps),
               '-i', '-', '-an', '-c:v', 'libx264', '-preset', 'veryfast',
               '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
               str(output)]
    count = 0
    last_frame = None
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        for frame in render(args.run, args.map, args.title, args.subtitle):
            encoder.stdin.write(frame.tobytes())
            last_frame = frame
            count += 1
        encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError('ffmpeg failed')
    if last_frame is not None:
        last_frame.save(poster, quality=92)
    print(f'wrote {output} ({count} frames at {args.fps} fps) and {poster}')


if __name__ == '__main__':
    main()
