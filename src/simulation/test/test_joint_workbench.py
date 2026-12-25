#!/usr/bin/env python3
"""统一启动脚本：验证导航模式、联合模式和退出时端口回收。"""
import json
import base64
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
from urllib.request import urlopen


def port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


root = Path(sys.argv[1]).resolve()
navigation_only = '--no-autoaim' in sys.argv[2:]
nav_port = port()
# 纯导航应忽略自瞄端口，即使它与导航端口相同。
aim_port = nav_port
if not navigation_only:
    while aim_port == nav_port:
        aim_port = port()
with tempfile.TemporaryDirectory(prefix='pure-nav-joint-workbench-') as temp:
    log = (Path(temp) / 'simulation.log').open('w+')
    env = dict(os.environ, PURE_NAV_SIM_HOST='127.0.0.1', PURE_NAV_SIM_PORT=str(nav_port),
               PURE_NAV_SIM_AUTOAIM_PORT=str(aim_port), PURE_NAV_SIM_RUN_DIR=temp,
               GZ_PARTITION='pure_nav_joint_workbench_' + str(os.getpid()))
    # 自瞄默认已切换为 Gazebo 渲染相机（需要 EGL），联合工作台冒烟测试显式
    # 退回理想虚拟相机，避免在无渲染环境下依赖 GPU/EGL。
    command = ['bash', str(root / 'scripts/runSimulation.sh'), '--duration', '20',
               '--virtual-camera']
    if navigation_only:
        command.append('--no-autoaim')
    process = subprocess.Popen(command,
                               cwd=root, env=env, stdout=log, stderr=log)
    try:
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise AssertionError('unified simulation exited during startup')
            try:
                with urlopen(f'http://127.0.0.1:{nav_port}/api/snapshot', timeout=.5) as response:
                    nav = json.load(response)
                if nav['accepts_goals'] and not nav['stale']:
                    if navigation_only:
                        break
                    with urlopen(f'http://127.0.0.1:{aim_port}/api/snapshot', timeout=.5) as response:
                        aim = json.load(response)
                    if not aim['stale'] and aim['solution']['status'] == 1:
                        break
            except (OSError, ValueError, KeyError):
                pass
            time.sleep(.05)
        else:
            raise AssertionError('simulation workbench did not become ready')
        if not navigation_only:
            assert nav['state']['session'] == aim['image']['session']
            assert aim['source'] == 'simulation_virtual_camera'
            image = aim['image']['data_url']
            assert image.startswith('data:image/jpeg;base64,')
            assert base64.b64decode(image.split(',', 1)[1]).startswith(b'\xff\xd8')
            with urlopen(f'http://127.0.0.1:{aim_port}/api/parameters') as response:
                assert 'simulation_autoaim' in {f['id'] for f in json.load(response)['files']}
        process.terminate()
        process.wait(timeout=6)
        for number in {nav_port, aim_port}:
            with socket.socket() as sock:
                assert sock.connect_ex(('127.0.0.1', number)) != 0, 'HTTP listener leaked'
        aim_snapshot = Path(temp) / 'autoaim.json'
        if navigation_only:
            assert not aim_snapshot.exists()
        else:
            assert json.loads(aim_snapshot.read_text())['solution']['status'] == 0
        print('Simulation workbench started and shut down cleanly')
    except Exception:
        log.seek(0)
        print(log.read()[-6000:], file=sys.stderr)
        raise
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=6)
        log.close()
