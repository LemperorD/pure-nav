#!/usr/bin/env python3
"""Native physics + real HTTP goal/cancel + bounded shutdown integration."""
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from functools import partial
from http.server import ThreadingHTTPServer
from urllib.request import Request, urlopen

root = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('nav_web', root / 'src/ui/web/server.py')
web = importlib.util.module_from_spec(spec)
spec.loader.exec_module(web)


def until(callback, seconds=8):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        try:
            value = callback()
            if value:
                return value
        except (OSError, ValueError, KeyError):
            pass
        time.sleep(.05)
    raise AssertionError('simulation condition timed out')


with tempfile.TemporaryDirectory(prefix='pure-nav-web-sim-') as directory:
    snapshot = Path(directory) / 'nav.json'
    log = (Path(directory) / 'sim.log').open('w+')
    config = Path(sys.argv[2]) if len(sys.argv) > 2 else root / 'config/simulation/classic.yaml'
    aim_snapshot = Path(directory) / 'aim.json'
    aim_args = (['--autoaim-config', str(root / 'config/simulation/autoaim.yaml'),
                 '--autoaim-snapshot', str(aim_snapshot)] if '--autoaim' in sys.argv else [])
    process = subprocess.Popen([sys.argv[1], '--config', str(config), '--snapshot', str(snapshot), '--duration', '25'] + aim_args, stdout=log, stderr=log)
    server = ThreadingHTTPServer(('127.0.0.1', 0), partial(web.Handler, snapshot=snapshot))
    worker = threading.Thread(target=server.serve_forever)
    worker.start()
    base = f'http://127.0.0.1:{server.server_port}'
    def read():
        with urlopen(base + '/api/snapshot', timeout=2) as response:
            return json.load(response)
    def ready():
        value = read()
        return value if value.get('accepts_goals') else None
    try:
        first = until(ready)
        assert first['goal']['task'] == 0
        assert not first['global_route']['points'] and not first['trajectory']['points']
        if aim_args:
            def aim_ready():
                data = web.load_snapshot(aim_snapshot, 'autoaim')
                return data if not data['stale'] and data['solution']['status'] == 1 else None
            aim = until(aim_ready)
            assert aim['source'] == 'simulation_virtual_camera'
            assert aim['image']['session'] == first['state']['session']
        origin = first['state']['position']
        def submit(action):
            body = dict(action=action, x=origin[0] + 1, y=origin[1], z=origin[2], yaw=0,
                        frame=first['state']['frame'], session=first['state']['session'])
            with urlopen(Request(base + '/api/goal', data=json.dumps(body).encode(),
                                headers={'Content-Type': 'application/json', 'X-Pure-Nav': '1'}), timeout=2) as response:
                assert response.status == 202
                return json.load(response)['task_id']
        task = submit('go')
        def moved():
            value = read()
            p = value['state']['position']
            return value if value['goal']['task_id'] == task and math.dist(p[:2], origin[:2]) > .35 else None
        moving = until(moved, 10)
        assert moving['global_route']['status'] == 1
        assert moving['state']['frame'] == moving['map']['frame'] == moving['surface']['frame'] == 1
        frames = {frame['name']: frame for frame in moving.get('frames', [])}
        assert frames['map']['position'] == frames['odom']['position'] == [0, 0, 0]
        assert frames['map']['orientation'] == frames['odom']['orientation'] == [0, 0, 0, 1]
        if 'base_footprint' in frames:
            assert math.dist(moving['state']['position'], frames['base_footprint']['position']) < 1e-8
        task = submit('cancel')
        def cancelled():
            value = read()
            return value if value['goal']['task_id'] == task and value['goal']['status'] == 'cancelled' else None
        stopped = until(cancelled)
        # A force-controlled chassis brakes physically instead of teleporting
        # velocity to zero. Check bounded settling, then sustained actual stop.
        sequence = int(stopped['state']['sequence'])
        def settled():
            value = read()
            return value if int(value['state']['sequence']) > sequence + 20 and math.hypot(*value['state']['velocity'][:2]) < .02 else None
        stopped = until(settled, 3)
        sequence = int(stopped['state']['sequence'])
        def advanced():
            value = read()
            return value if int(value['state']['sequence']) > sequence + 20 else None
        after = until(advanced)
        assert math.dist(stopped['state']['position'][:2], after['state']['position'][:2]) < .03
        print('Real HTTP go -> planner/MPC motion -> cancel -> physical stop passed')
    except Exception:
        log.seek(0)
        print(log.read()[-4000:], file=sys.stderr)
        raise
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        server.shutdown()
        server.server_close()
        worker.join()
        log.close()
    final = json.loads(snapshot.read_text())
    assert not final['accepts_goals'] and final['state']['status'] == 3
    assert process.returncode == 0
