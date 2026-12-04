#!/usr/bin/env python3
"""双端口隔离、信号回收、端口冲突及自瞄快照合同。"""
import json
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[3]
BINARY = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 else ROOT / 'bin/pure_nav_ui_process'
sys.path.insert(0, str(ROOT / 'src/ui/web'))
from parameters import ParameterStore
from server import load_snapshot


def port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


class DualWorkbenchTest(unittest.TestCase):
    def test_catalog_and_direct_access(self):
        nav, aim = ParameterStore(workspace='navigation'), ParameterStore(workspace='autoaim')
        self.assertNotIn('autoaim', {f['id'] for f in nav.catalog()})
        self.assertNotIn('navigation', {f['id'] for f in aim.catalog()})
        for store, key in [(nav, 'autoaim'), (aim, 'navigation')]:
            with self.assertRaises(ValueError):
                store.read(key)
            with self.assertRaises(ValueError):
                store.update(dict(id=key, content='x', revision='x'), save=True)
        self.assertIn('hik', {f['id'] for f in aim.catalog()})

    def test_dual_port_lifecycle(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            snapshot = root / 'autoaim.json'
            snapshot.write_text(json.dumps(dict(version=1, kind='autoaim', published_ms=time.time()*1000,
                image={}, prediction={}, solution={}, detections=[])))
            self.assertFalse(load_snapshot(snapshot, 'autoaim')['stale'])
            ports = [port(), port()]
            while ports[0] == ports[1]:
                ports[1] = port()
            (root/'prior.yaml').write_text('image: prior.pgm\nresolution: 0.1\norigin: [2,3,0]\n')
            (root/'prior.pgm').write_bytes(b'P5\n2 1\n255\n\x00\xff')
            config = root / 'ui.yaml'
            config.write_text(f'snapshot: nav.json\nautoaim_snapshot: autoaim.json\nvisual: {{enabled: false}}\nweb: {{enabled: true, host: 127.0.0.1, port: {ports[0]}, autoaim_port: {ports[1]}, prior_map: prior.yaml}}\n')
            command = [str(BINARY), '--config', str(config)]
            process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 8
                while True:
                    try:
                        with urlopen(f'http://127.0.0.1:{ports[1]}/api/snapshot', timeout=.3) as response:
                            self.assertEqual(json.load(response)['kind'], 'autoaim')
                        break
                    except OSError:
                        if process.poll() is not None or time.monotonic() > deadline:
                            self.fail('dual server startup failed')
                        time.sleep(.05)
                for number, expected, hidden in [(ports[0], 'navigation', 'autoaim'), (ports[1], 'autoaim', 'navigation')]:
                    base = f'http://127.0.0.1:{number}'
                    with urlopen(base + '/api/prior-map') as response:
                        prior=json.load(response)
                        if expected=='navigation':
                            self.assertEqual(prior['origin'],[2,3,0])
                            self.assertEqual(prior['width'],2)
                        else:
                            self.assertTrue(prior['unavailable'])
                    with urlopen(base + '/api/parameters') as response:
                        ids = {f['id'] for f in json.load(response)['files']}
                        self.assertIn(expected, ids)
                        self.assertNotIn(hidden, ids)
                    with self.assertRaises(HTTPError) as error:
                        urlopen(base + '/api/parameters?id=' + hidden)
                    self.assertEqual(error.exception.code, 400)
                    with urlopen(base + '/') as response:
                        self.assertIn(('自瞄' if expected == 'autoaim' else '导航').encode(), response.read())
                with self.assertRaises(HTTPError) as error:
                    urlopen(Request(f'http://127.0.0.1:{ports[1]}/api/goal', data=b'{}'))
                self.assertEqual(error.exception.code, 404)
                process.send_signal(signal.SIGTERM)
                process.communicate(timeout=5)
                self.assertEqual(process.returncode, 0)
                for number in ports:
                    with socket.socket() as sock:
                        self.assertNotEqual(sock.connect_ex(('127.0.0.1', number)), 0)
                with socket.socket() as blocker:
                    blocker.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    blocker.bind(('127.0.0.1', ports[1])); blocker.listen()
                    result = subprocess.run(command, capture_output=True, timeout=5)
                    self.assertNotEqual(result.returncode, 0)
                    with socket.socket() as sock:
                        self.assertNotEqual(sock.connect_ex(('127.0.0.1', ports[0])), 0)
            finally:
                if process.poll() is None:
                    process.terminate(); process.communicate(timeout=5)


if __name__ == '__main__':
    unittest.main()
