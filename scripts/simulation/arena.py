#!/usr/bin/env python3
"""Build a reproducible two-vehicle arena, launch navigation and optional video."""
import argparse
import math
import os
from pathlib import Path
import random
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml

import prepareGuganavSimulation as sim
from armor_materials import apply_team

ROOT = sim.ROOT
ASSETS = sim.ASSETS
MOUNTS = {'lidar_chassis_robot': 'chassis', 'lidar_bigyaw_robot': 'gimbal'}


def save_yaml(path, values):
    path.write_text(yaml.safe_dump(values, sort_keys=False))


def map_bundle(field, directory):
    """Sample the static field STL in the same world frame as the PGM when available."""
    if not field.get('grid') or not field.get('mesh'):
        return dict(grid=None, pointcloud=None, frame='world',
                    points=0, bounds_xy=None)
    grid = ASSETS / field['grid']
    meta = yaml.safe_load(grid.read_text())
    from PIL import Image
    raster = np.asarray(Image.open(grid.with_name(meta['image'])))
    mesh = ASSETS / field['mesh']
    model = ET.parse(mesh.parents[1] / 'model.sdf')
    xyz = np.fromstring(model.findtext('model/link/pose'), sep=' ')
    if np.any(xyz[3:]) or meta['origin'][2]:
        raise ValueError('expected axis-aligned map')
    triangles = np.fromfile(mesh, offset=84, dtype=[
        ('normal', '<3f'), ('v', '<(3,3)f'), ('attr', '<u2')])['v'] + xyz[:3]
    # Uniform area sampling avoids oversampling the short sides of long triangles.
    rng = np.random.default_rng(0)
    samples = []
    for a, b, c in triangles:
        area = np.linalg.norm(np.cross(b-a, c-a)) / 2
        uv = rng.random((math.ceil(area / 0.035**2), 2))
        over = uv.sum(axis=1) > 1
        uv[over] = 1 - uv[over]
        samples.append(a + uv[:, :1]*(b-a) + uv[:, 1:]*(c-a))
    cloud = np.concatenate(samples).astype('<f4')
    origin = np.array(meta['origin'][:2])
    end = origin + meta['resolution'] * np.array(raster.shape[::-1])
    # Allow outer perimeter wall thickness on full-size RMUC STL meshes.
    bound_tol = 1.0 if grid.stem == 'rmuc_2026' else 2 * meta['resolution']
    if max(abs(cloud[:, :2].min(0)-origin).max(),
           abs(cloud[:, :2].max(0)-end).max()) > bound_tol:
        raise ValueError('world and occupancy grid bounds disagree')
    x, y = np.floor((field['spawn'][:2] - origin)/meta['resolution']).astype(int)
    if not (0 <= x < raster.shape[1] and 0 <= y < raster.shape[0]
            and raster[-1-y, x] > 255*(1-meta['free_thresh'])):
        raise ValueError('spawn outside free space')
    path = directory / (grid.stem + '_world.pcd')
    with path.open('wb') as f:
        f.write(('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                 f'WIDTH {len(cloud)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                 f'POINTS {len(cloud)}\nDATA binary\n').encode())
        cloud.tofile(f)
    return dict(grid=str(grid), pointcloud=str(path), frame='world',
                points=len(cloud), bounds_xy=[origin.tolist(), end.tolist()])


def pose(values):
    return ' '.join(map(str, values))


def add_mujoco_chassis(worldbody, field, vehicle, mount):
    """Inject the kinematic chassis rigid body and return the vehicle SDF model."""
    model = ET.parse(sim.ROBOTS / (vehicle + '.sdf')).find('model')
    sim._configure_lidar_mount(model, mount)
    resolve = sim._model_frames(model)
    transform = sim._matmul(sim._rigid_inverse(resolve('chassis')),
                            resolve('front_mid360'))
    body = worldbody.find("body[@name='chassis']")
    if body is None:
        body = ET.SubElement(worldbody, 'body', name='chassis')
        ET.SubElement(body, 'inertial', pos='0 0 0.055', mass='15',
                      diaginertia='0.093125 0.183125 0.234')
        ET.SubElement(body, 'freejoint', name='chassis_free')
    body.set('pos', pose(field['spawn'][:3]))
    body.set('quat', pose([math.cos(field['spawn'][5]/2), 0, 0,
                           math.sin(field['spawn'][5]/2)]))
    site = body.find("site[@name='lidar']")
    if site is None:
        site = ET.SubElement(body, 'site', name='lidar')
    site.set('pos', pose(sim._pose_yaml(transform)['position_m']))
    for geom in body.findall('geom'):
        body.remove(geom)
    for box in model.findall("link[@name='chassis']/collision"):
        size = np.fromstring(box.findtext('geometry/box/size'), sep=' ')
        ET.SubElement(body, 'geom', type='box', size=pose(size/2),
                      pos=pose(box.findtext('pose').split()[:3]),
                      contype='0', conaffinity='0')
    return model


def add_gate(world, ego, clearance):
    """Test fixture for the two head envelopes, with a level 0.5 m floor."""
    from rotating_targets import _box_collision, _box_visual
    model = ET.SubElement(world, 'model', name='clearance_gate')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='beam')
    color = dict(ambient='0.65 0.35 0.035 1', diffuse='0.77 0.36 0.01 1')
    for name, x, z, width, height in [
            ('beam', .48, clearance+.62, 2.32, .24),
            ('left', -.63, .5+clearance/2, .1, clearance),
            ('right', 1.59, .5+clearance/2, .1, clearance)]:
        transform = (x, -2., z, 0, 0, 0)
        size = (width, .25, height)
        _box_collision(link, name, transform, size)
        _box_visual(link, name, transform, size, color)
    # The lidar_chassis_robot model has only a visual for its upper assembly.
    pitch = ego.find("link[@name='gimbal_pitch']")
    if pitch.find('collision') is None:
        _box_collision(pitch, 'head_envelope', (0, 0, 0, 0, 0, 0), (.22, .14, .12))


def style_field(world):
    """Contrast the platform edges and spawn lines without changing collision geometry."""
    from rotating_targets import _box_visual
    field = world.find("model[@name='rmul_2026']/model/link/visual/material")
    if field is None:
        return
    field.find('ambient').text = '0.08 0.095 0.12 1'
    field.find('diffuse').text = '0.15 0.18 0.22 1'
    marks = ET.SubElement(world, 'model', name='floor_markings')
    ET.SubElement(marks, 'static').text = 'true'
    link = ET.SubElement(marks, 'link', name='paint')

    def stripe(x, y, z, length, width, color, yaw=0):
        v = _box_visual(link, f'stripe_{len(link)}', (x, y, z, 0, 0, yaw),
                        (length, width, .001),
                        dict(ambient=color, diffuse=color))
        ET.SubElement(v, 'cast_shadows').text = 'false'
        ET.SubElement(v, 'visibility_flags').text = '4'

    white = '0.48 0.52 0.55 1'
    for side, color in ((-1, '0.64 0.045 0.028 1'), (1, '0.018 0.22 0.78 1')):
        stripe(.5, 3.68*side, .502, 2.66, .12, color)
        for x in [-.83, 1.83]:
            stripe(x, 2*side, .502, 3.4, .048, color, math.pi/2)
        for i in range(8):
            stripe(.5 + side*2.49, -side*(3.67-i*.53), .702, .32, .105,
                   color, math.pi/4)
    for i in range(9):
        stripe(-.7+i*.3, 0, .502, .17, .034, white)


def cameras(world, ego, field):
    front = ego.find(".//sensor[@type='camera']")
    topic = f"/model/{ego.get('name')}/camera/image"
    ET.SubElement(front, 'topic').text = topic
    front.find('update_rate').text = '24'
    tripod = ET.SubElement(world, 'model', name='arena_camera')
    ET.SubElement(tripod, 'static').text = 'true'
    link = ET.SubElement(tripod, 'link', name='tripod')
    wide = ET.SubElement(link, 'sensor', type='camera', name='wide')
    for key, value in dict(pose=pose(field['wide']), topic='/arena/wide',
                           always_on='true', update_rate='24').items():
        ET.SubElement(wide, key).text = value
    view = ET.SubElement(wide, 'camera')
    ET.SubElement(view, 'horizontal_fov').text = '1.73'
    image = ET.SubElement(view, 'image')
    for key, value in dict(width='1280', height='720', format='R8G8B8').items():
        ET.SubElement(image, key).text = value
    clip = ET.SubElement(view, 'clip')
    ET.SubElement(clip, 'near').text = '0.06'
    ET.SubElement(clip, 'far').text = '80'


def generate(settings, directory, render=True, record=False):
    directory.mkdir(exist_ok=True, parents=True)
    vehicle = settings['vehicle']
    mount = MOUNTS[vehicle]
    field = settings['fields'][settings['world']]
    if settings['duck'] and mount != 'gimbal':
        raise ValueError('底盘雷达车不支持低头过洞')
    maps = map_bundle(field, directory)
    output = directory / 'simulation.yaml'
    if settings['backend'] == 'mujoco':
        world = settings['world']
        if world != 'rmul_2026' and not world.startswith('simmaster_'):
            raise ValueError(
                'MuJoCo 仅支持 RMUL 2026 或 simmaster_* 运动学导航场景')
        if settings['duck'] or record or settings.get('gate'):
            raise ValueError('MuJoCo 不支持低头、录像或限高门架，请用 Gazebo')
        if world == 'rmul_2026':
            base = ASSETS / 'mujoco/rmul_2026.xml'
            xml = ET.parse(base)
            xml.find('asset/mesh').set('file', str(ASSETS / field['mesh']))
            worldbody = xml.find('worldbody')
        else:
            base = ASSETS / 'mujoco' / world / 'model.xml'
            if not base.is_file():
                raise FileNotFoundError(f'缺少 {world} MuJoCo 场景: {base}')
            xml = ET.parse(base)
            worldbody = xml.find('worldbody')
            if worldbody is None:
                raise ValueError(f'{world} model.xml 缺少 worldbody')
            # simulation.xml is generated in run/match/; resolve includes such
            # as props.xml to absolute paths inside the imported arena directory.
            for include in xml.getroot().iter('include'):
                filename = (include.get('file') or '').strip()
                if not filename:
                    raise ValueError(f'{world} model.xml 含空 include')
                resolved = (base.parent / filename).resolve()
                if not resolved.is_file():
                    raise FileNotFoundError(
                        f'{world} include 未找到: {base.parent / filename}')
                include.set('file', str(resolved))
        model = add_mujoco_chassis(worldbody, field, vehicle, mount)
        xml.write(output.with_suffix('.xml'))
        config = yaml.safe_load((ROOT/'config/simulation/mujoco.yaml').read_text())
        config.update(world='simulation.xml', lidar_mount=mount,
                      base_height_m=float(model.findtext("link[@name='chassis']/pose").split()[2]))
    elif settings['backend'] == 'gazebosim':
        sim.prepare(settings['world'], vehicle, 'red', output,
                    render_sensors=render, lidar_mount=mount, outpost=True,
                    rune=(settings['world'] != 'rmuc2027_mjarena'),
                    rune_mode=settings.get('rune_mode', 'small'),
                    rune_direction=settings.get('rune_direction', 1),
                    outpost_direction=settings.get('outpost_direction', 1),
                    outpost_anchor=field.get('outpost'),
                    rune_anchor=field.get('rune'))
        config = yaml.safe_load(output.read_text())
        tree = ET.parse(output.with_suffix('.sdf'))
        world = tree.find('world')
        ego = world.find(f"model[@name='{config['model']}']")
        ego.find('pose').text = pose(field['spawn'])
        # Flag 2 is ego geometry, 4 is ground paint. Keep both out of lidar.
        camera = ego.find(".//sensor[@type='camera']/camera")
        ET.SubElement(camera, 'visibility_mask').text = str(0xffffffff ^ 2)
        ego.find(".//sensor[@type='gpu_lidar']//visibility_mask").text = str(0xffffffff ^ 6)
        if vehicle == 'lidar_bigyaw_robot':
            # The imported CAD defaults to white metal, which clips under stadium lights.
            for visual in ego.findall("link[@name='gimbal_yaw']/visual"):
                for tag in ('ambient', 'diffuse'):
                    visual.find('material/'+tag).text = '0.22 0.04 0.035 1'
        if record:
            cameras(world, ego, field)
        else:
            cam_sensor = ego.find(".//sensor[@type='camera']")
            ET.SubElement(cam_sensor, 'topic').text = (
                f"/model/{config['model']}/camera/image")
            # 交互调试模式下将相机与激光采样对齐算法实际输入（640x480@15Hz、900x32@10Hz），
            # 显著降低 Ogre2 渲染与 ROG-Map 射线计算负载，录像模式保持原高分辨率。
            cam_rate = cam_sensor.find('update_rate')
            if cam_rate is not None:
                cam_rate.text = '15'
            cam_img = cam_sensor.find('camera/image')
            if cam_img is not None:
                w = cam_img.find('width')
                h = cam_img.find('height')
                if w is not None:
                    w.text = '640'
                if h is not None:
                    h.text = '480'
            lidar_sensor = ego.find(".//sensor[@type='gpu_lidar']")
            if lidar_sensor is not None:
                l_rate = lidar_sensor.find('update_rate')
                if l_rate is not None:
                    l_rate.text = '10.0'
                # 450x64 球面深度图（与 900x32 等射线数）提供 0.92° 纵向分辨率，
                # 供 Mid-360 非重复花瓣轨迹做保边插值而不增加 Ogre2 GPU 渲染负担。
                h_samples = lidar_sensor.find('ray/scan/horizontal/samples')
                if h_samples is not None:
                    h_samples.text = '450'
                v_samples = lidar_sensor.find('ray/scan/vertical/samples')
                if v_samples is not None:
                    v_samples.text = '64'
        if settings.get('gate'):
            add_gate(world, ego, field['clearance_m'])
        style_field(world)
        actors = []
        rng = random.Random(settings['seed'])
        count = settings['blue_count']
        if not 0 <= count <= len(field['patrols']):
            raise ValueError('blue_count 超出地图巡逻区数量')
        for i, (x, y, radius, speed) in enumerate(field['patrols'][:count]):
            actor = ET.parse(sim.ROBOTS / 'lidar_chassis_robot.sdf').find('model')
            name = f'blue_{i+1}'
            actor.set('name', name)
            heading = -math.pi/2 + rng.uniform(-0.3, 0.3)
            actor.find('pose').text = pose([x, y, field['spawn'][2], 0, 0, heading])
            for link in actor.findall('link'):
                for sensor in link.findall('sensor'):
                    link.remove(sensor)
            apply_team(actor, 'blue', 'sentry', i+3)
            for flag in actor.findall('.//visibility_flags'):
                flag.text = '1'
            world.append(actor)
            actors.append(dict(model=name, chassis_link='chassis', motion='random_patrol',
                               center_m=[x, y, field['spawn'][2]], amplitude_m=radius,
                               phase_rad=rng.random()*math.pi, max_speed_mps=speed,
                               heading_rad=heading))
        if actors:
            config['scenario'] = dict(enabled=True, actors=actors)
        sim.save_xml(tree.getroot(), output.with_suffix('.sdf'))
    else:
        raise ValueError('unknown backend')
    # Conservative simulation envelopes, not a mechanical calibration.
    config['navigation_envelope'] = dict(length_m=.56, width_m=.52,
                                         height_m=.60 if mount == 'chassis' else .55)
    save_yaml(output, config)
    save_yaml(directory / 'arena.yaml', dict(settings, maps=maps, scene=config['world']))
    return output


class Cameras:
    """Record native RGB frames by simulation timestamp, independent of wall time."""
    def __init__(self, directory, model, world):
        from gz.transport13 import Node
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.pose_v_pb2 import Pose_V
        from PIL import Image as Bitmap

        self.node = Node()
        self.directory = directory
        self.views = ['first_person', 'third_person']
        self.poses = []
        self.callbacks = []

        def stamp(msg):
            return msg.header.stamp.sec * 10**9 + msg.header.stamp.nsec

        def camera(path):
            path.mkdir()

            def receive(msg):
                if msg.step != msg.width * 3:
                    return
                image = Bitmap.frombytes('RGB', (msg.width, msg.height), msg.data)
                image.save(path / f'{stamp(msg):015}.jpg', quality=95)
            return receive

        def track(msg):
            for p in msg.pose:
                if p.name.startswith('blue_') or p.name == model:
                    self.poses.append((stamp(msg), p.name, p.position.x,
                                       p.position.y, p.position.z))
        self.callbacks.append(track)
        self.node.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', track)
        for view, topic in zip(self.views, (f'/model/{model}/camera/image', '/arena/wide')):
            cb = camera(directory / view)
            self.callbacks.append(cb)
            if not self.node.subscribe(Image, topic, cb):
                raise RuntimeError(f'failed subscribing to {topic}')

    def encode(self):
        import csv
        with (self.directory / 'poses.csv').open('w') as stream:
            writer = csv.writer(stream)
            writer.writerow(['ns', 'model', 'x', 'y', 'z'])
            writer.writerows(self.poses)
        frames = {v: sorted((self.directory/v).glob('*.jpg')) for v in self.views}
        if any(len(f) < 2 for f in frames.values()):
            raise RuntimeError('incomplete camera streams')
        start = max(int(f[0].stem) for f in frames.values())
        end = min(int(f[-1].stem) for f in frames.values())
        if end <= start:
            raise RuntimeError('no common camera time')
        for view, paths in frames.items():
            from bisect import bisect_left
            times = [int(p.stem) for p in paths]
            # Resample both views on the same simulation clock, including dropped frames.
            with subprocess.Popen([
                    'ffmpeg', '-v', 'error', '-y', '-f', 'image2pipe', '-framerate',
                    '24', '-vcodec', 'mjpeg', '-i', '-', '-an', '-vf', 'scale=1280:720',
                    '-c:v', 'libx264', '-preset', 'fast', '-crf', '17', '-pix_fmt',
                    'yuv420p', '-movflags', '+faststart', str(self.directory/(view+'.mp4'))],
                    stdin=subprocess.PIPE) as encoder:
                for i in range(round((end-start)*24/1e9)):
                    t = start + round(i*1e9/24)
                    j = bisect_left(times, t)
                    if j and times[j]-t > t-times[j-1]:
                        j -= 1
                    encoder.stdin.write(paths[j].read_bytes())
                encoder.stdin.close()
                if encoder.wait():
                    raise RuntimeError('ffmpeg failed')
            print(view, len(times), 'frames', start, end, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--arena', type=Path, default=ROOT/'config/simulation/arena.yaml')
    parser.add_argument('--robot', '--vehicle', dest='vehicle', choices=MOUNTS)
    parser.add_argument('--backend', choices=['gazebosim', 'mujoco'])
    parser.add_argument('--world')
    parser.add_argument('--rune-mode', choices=('small', 'large'))
    parser.add_argument('--rune-direction', type=int, choices=(-1, 1))
    parser.add_argument('--outpost-direction', type=int, choices=(-1, 1))
    parser.add_argument('--blue-count', type=int)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--gui', action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument('--rviz', action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument('--ros2-bridge', action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument('--gate', action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument('--duck', action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument('--no-autoaim', action='store_true')
    parser.add_argument('--no-web', action='store_true')
    parser.add_argument('--video-dir', type=Path)
    parser.add_argument('--prepare-only', action='store_true')
    parser.add_argument('--goal', nargs=2, type=float, metavar=('X', 'Y'),
                        help='指定测试目标（世界系，米），默认等待手动选点')
    args, nav = parser.parse_known_args()
    settings = yaml.safe_load(args.arena.read_text())
    for key in ('backend', 'vehicle', 'gui', 'duck', 'gate', 'world',
                'blue_count', 'seed', 'rune_mode', 'rune_direction', 'outpost_direction'):
        if getattr(args, key) is not None:
            settings[key] = getattr(args, key)
    if settings['world'] not in settings['fields']:
        parser.error('需要为该场地配置地图与出生点。单车旧场景可用 --single。')
    gz = settings['backend'] == 'gazebosim'
    gui = settings['gui'] and gz
    vision = gz and not args.no_autoaim
    directory = (args.video_dir or Path(os.getenv('PURE_NAV_SIM_RUN_DIR', ROOT/'run'))/'match').resolve()
    if args.video_dir and any((directory/v).exists() for v in ['first_person', 'third_person']):
        parser.error('录像目录已存在，请指定新目录')
    output = generate(settings, directory, vision or gui or bool(args.video_dir),
                      bool(args.video_dir))
    print(output, flush=True)
    if args.prepare_only:
        return
    if not gz:
        print('MuJoCo 运动学模式，仅红方导航，不启用 Gazebo GUI、动态车和视觉。')
    if gui and not (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
        print('无桌面显示，跳过 Gazebo GUI。')
        gui = False
    os.environ.setdefault('GZ_PARTITION', f'pn_arena_{os.getpid()}')
    field = settings['fields'][settings['world']]
    cmd = [str(ROOT/'bin/pure_nav_sim_navigation'), '--config', str(output),
           '--snapshot', str(directory/'navigation.json')]
    if args.goal is not None:
        cmd += ['--goal', *map(str, args.goal)]
    else:
        print('红车等待手动导航点。自动测试可用 --goal X Y 指定目标。', flush=True)
    if settings['duck']:
        cmd += ['--gimbal-mode', 'duck']
    web = ['python3', str(ROOT/'src/ui/web/server.py'), '--snapshot',
           str(directory/'navigation.json'),
           '--host', os.getenv('PURE_NAV_SIM_HOST', '127.0.0.1'),
           '--port', os.getenv('PURE_NAV_SIM_PORT', '8080')]
    if field.get('grid'):
        web += ['--prior-map', str(ASSETS/field['grid'])]
    if vision:
        aim = ['--autoaim-snapshot', str(directory/'autoaim.json')]
        cmd += aim + ['--autoaim-config', str(ROOT/'config/simulation/vision_rendered.yaml'),
                      '--autoaim-log', str(directory/'vision.jsonl')]
        web += aim + ['--autoaim-port', os.getenv('PURE_NAV_SIM_AUTOAIM_PORT', '8081')]
    if args.video_dir and '--duration' not in nav:
        cmd += ['--duration', '12']
    recorder = None
    if args.video_dir:
        world = ET.parse(output.with_suffix('.sdf')).find('world')
        recorder = Cameras(directory, yaml.safe_load(output.read_text())['model'], world.get('name'))
    services = []
    process = None
    try:
        if not args.no_web:
            services.append(('web', subprocess.Popen(web), 'service'))
        if gui:
            services.append(('gazebo_gui', subprocess.Popen(
                ['gz', 'sim', '-g', '--gui-config', str(ASSETS/'gui/gui.config')]), 'gui'))
        rviz_bin = ROOT/'bin/pure_nav_rviz'
        if args.rviz and (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')) and rviz_bin.is_file():
            services.append(('pure_nav_rviz', subprocess.Popen(
                [str(rviz_bin), '--snapshot', str(directory/'navigation.json')]), 'rviz'))
        ros2_bin = ROOT/'bin/pure_nav_ros2_bridge'
        if args.ros2_bridge and ros2_bin.is_file():
            services.append(('pure_nav_ros2_bridge', subprocess.Popen(
                [str(ros2_bin), '--snapshot', str(directory/'navigation.json')]), 'service'))
        with (directory/'navigation.log').open('w') as log:
            process = subprocess.Popen(cmd+nav, stdout=log)
            user_closed_gui = False
            while process.poll() is None:
                for idx in list(range(len(services))):
                    name, proc, kind = services[idx]
                    rc = proc.poll()
                    if rc is None:
                        continue
                    if rc == 0 and kind == 'rviz' and any(k == 'gui' and p.poll() is None for _, p, k in services):
                        print('[arena] pure_nav_rviz 已关闭，仿真继续运行（关闭 Gazebo 或 Ctrl-C 退出）。', flush=True)
                        services.pop(idx)
                        break
                    if rc == 0 and kind in ('gui', 'rviz'):
                        print(f'[arena] {name} 已关闭，正在停止仿真...', flush=True)
                        user_closed_gui = True
                        break
                    raise RuntimeError(f'{name} exited with code {rc}')
                if user_closed_gui:
                    process.terminate()
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                    break
                time.sleep(.2)
            if not user_closed_gui and process.returncode:
                raise RuntimeError(f'navigation exited {process.returncode}')
        lines = (directory/'navigation.log').read_text().splitlines()
        if lines:
            print(lines[-1])
        if recorder and not user_closed_gui:
            recorder.encode()
    except KeyboardInterrupt:
        print('\n[arena] 收到中断信号，正在停止仿真...', flush=True)
    finally:
        all_children = [p for _, p, _ in services] + ([process] if process else [])
        for child in all_children:
            if child.poll() is None:
                child.terminate()
        for child in all_children:
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


if __name__ == '__main__':
    main()
