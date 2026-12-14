#!/usr/bin/env python3
"""Record the C++ MuJoCo navigation run using its 25 Hz world pose trace."""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

os.environ.setdefault('MUJOCO_GL', 'osmesa')
import mujoco as mj


ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / 'assets/simulation/mujoco/step_chassis'
GOAL = (0.6, -2.3)
FPS = 25
TEAL = '#50e1c4'
GOLD = '#ffb857'
PALE = '#97afbe'


def navigate():
    with tempfile.TemporaryDirectory() as directory:
        snapshot = Path(directory) / 'navigation.json'
        run = subprocess.run([
            ROOT / 'bin/pure_nav_sim_navigation', '--config', SCENE / 'navigation.yaml',
            '--goal', *map(str, GOAL), '--duration', '25', '--fast', '--trace-poses',
            '--require-arrival', '--snapshot', snapshot,
        ], cwd=ROOT, text=True, capture_output=True)
        if run.returncode:
            raise RuntimeError(run.stdout[-500:] + run.stderr[-500:])
        surface = json.loads(snapshot.read_text())['surface']
    poses = np.array([[float(value) for value in line.split()[1:]]
                      for line in run.stderr.splitlines() if line.startswith('sample ')])
    if poses.shape != (625, 9) or not np.all(np.isfinite(poses)) or not poses[-1, -1]:
        raise ValueError('Expected a complete 25 s trace ending at the goal')
    print(run.stdout.strip().splitlines()[-1], flush=True)
    arrival = np.flatnonzero(poses[:, -1])[0]
    return poses[:arrival + 2 * FPS], surface


def overlay(scene, route):
    def add(kind, size, pos, color):
        geom = scene.geoms[scene.ngeom]
        mj.mjv_initGeom(geom, kind, np.array(size, float), np.array(pos, float),
                        np.eye(3).ravel(), np.array(color, np.float32))
        scene.ngeom += 1
        return geom

    grid = (0.35, 0.43, 0.50, 1)
    for col in range(-11, 14):
        add(mj.mjtGeom.mjGEOM_BOX, (.002, 4, .0005), (col / 2, 0, .501), grid)
    for row in range(-8, 9):
        add(mj.mjtGeom.mjGEOM_BOX, (6, .002, .0005), (.5, row / 2, .501), grid)
    add(mj.mjtGeom.mjGEOM_CYLINDER, (.14, .003, 0), (*GOAL, .504), (1, .55, .08, 1))
    for start, end in zip(route[:-1:4], route[4::4]):
        if np.linalg.norm(end - start) > .001:
            trail = add(mj.mjtGeom.mjGEOM_CAPSULE, (0, 0, 0), (0, 0, 0), (0, .61, .53, 1))
            mj.mjv_connector(trail, mj.mjtGeom.mjGEOM_CAPSULE, .012,
                             np.r_[start, .507], np.r_[end, .507])


def panel(surface, poses):
    font = subprocess.check_output(['fc-match', '-f', '%{file}', 'Noto Sans CJK SC'], text=True)
    fonts = {size: ImageFont.truetype(font, size) for size in (16, 18, 23, 30)}
    background = Image.new('RGB', (384, 720), '#101e2b')
    draw = ImageDraw.Draw(background)
    draw.text((26, 24), 'PURE NAV     /     MUJOCO', TEAL, fonts[16])
    draw.text((24, 53), '底盘绕障导航', 'white', fonts[30])
    draw.text((26, 108), 'RMUL 2026   ·   运动学真值回放', PALE, fonts[18])
    scale = 25

    def project(point):
        return round(192 + (point[0] - .5) * scale), round(278 - point[1] * scale)

    half = scale * surface['resolution_m'] / 2
    for x_pos, y_pos, height in surface['points']:
        col, row = project((x_pos, y_pos))
        color = '#243949' if abs(height - .5) < .08 else '#617887'
        draw.rectangle((col - half, row - half, col + half, row + half), color)
    route = [project(pos) for pos in poses[:, 1:3]]
    for (col, row), color in [(route[0], 'white'), (project(GOAL), GOLD)]:
        draw.ellipse((col - 6, row - 6, col + 6, row + 6), fill=color)
    draw.text((27, 402), '● 起点', 'white', fonts[16])
    draw.text((132, 402), '━ 实际轨迹', TEAL, fonts[16])
    draw.text((273, 402), '● 终点', GOLD, fonts[16])
    draw.line((26, 455, 358, 455), '#344a58')
    for index, label in enumerate(['仿真时间', '累计里程', '距终点']):
        draw.text((26, 477 + 46 * index), label, PALE, fonts[18])
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(poses[:, 1:3], axis=0), axis=1))]

    def frame(index):
        image = background.copy()
        draw = ImageDraw.Draw(image)
        if index:
            draw.line(route[:index + 1], TEAL, width=3)
        col, row = route[index]
        draw.ellipse((col - 5, row - 5, col + 5, row + 5), fill=TEAL, outline='white')
        pose = poses[index]
        remaining = np.linalg.norm(pose[1:3] - GOAL)
        values = [f'{pose[0]:.2f} s', f'{distance[index]:.2f} m', f'{remaining:.3f} m']
        for line, value in enumerate(values):
            draw.text((358, 473 + 46 * line), value, 'white', fonts[23], anchor='ra')
        draw.rounded_rectangle((26, 629, 358, 688), 9, '#1b3b42')
        status = '已到达终点' if pose[-1] else 'MPC  ·  导航中'
        draw.text((192, 656), status, TEAL, fonts[23], anchor='mm')
        return image

    return frame


def record(output):
    poses, surface = navigate()
    draw_panel = panel(surface, poses)
    model = mj.MjModel.from_xml_path(str(SCENE / 'scene.xml'))
    data = mj.MjData(model)
    model.vis.global_.offwidth = 896
    model.vis.global_.offheight = 720
    model.vis.quality.offsamples = 2
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    output.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as directory:
        video = Path(directory) / 'navigation.mp4'
        command = ['ffmpeg', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                   '-s', '1280x720', '-r', str(FPS), '-i', '-', '-an', '-c:v', 'libx264',
                   '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', video]
        with mj.Renderer(model, height=720, width=896) as renderer, \
                subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
            for index, pose in enumerate(poses):
                data.qpos[:] = pose[1:8]
                mj.mj_forward(model, data)
                progress = index / (len(poses) - 1)
                zoom = math.sin(math.pi * progress) ** 2
                camera.lookat[:] = pose[1:4] + [0, 0, .12]
                camera.distance = 1.35 + 1.5 * zoom
                camera.azimuth = 190 - 122 * progress
                camera.elevation = -32 - 30 * zoom
                renderer.update_scene(data, camera=camera)
                overlay(renderer.scene, poses[:index + 1, 1:3])
                frame = Image.new('RGB', (1280, 720))
                frame.paste(Image.fromarray(renderer.render()))
                frame.paste(draw_panel(index), (896, 0))
                encoder.stdin.write(frame.tobytes())
        if encoder.returncode:
            raise RuntimeError('FFmpeg failed')
        video.replace(output)
    print(f'{output}: {len(poses)} frames at {FPS} fps')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'run/step-navigation.mp4')
    record(parser.parse_args().output)
