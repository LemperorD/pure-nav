#!/usr/bin/env python3
"""使用真实模块校验器，在隔离配置树中验证 HTTP 保存链路。"""
import json
from functools import partial
from http.server import ThreadingHTTPServer
from pathlib import Path
import shutil
import sys
import tempfile
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

WEB = Path(__file__).parents[1] / 'web'
sys.path.insert(0, str(WEB))
from parameters import CONFIGS, ROOT, ParameterStore
from server import Handler

VALIDATOR = Path(sys.argv[1]).resolve()
del sys.argv[1:]


class ParameterTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='pure-nav-parameters-')
        self.root = Path(self.temp.name)
        shutil.copytree(ROOT / 'config', self.root / 'config')
        # 配置引用的仿真世界及建图输出目录沿用隔离树。
        shutil.copytree(ROOT / 'assets/simulation', self.root / 'assets/simulation')
        for _, relative, _ in CONFIGS.values():
            target = self.root / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / relative, target)
        self.store = ParameterStore(self.root, VALIDATOR)
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), partial(
            Handler, snapshot=self.root / 'snapshot.json', parameters=self.store))
        self.thread = threading.Thread(target=self.server.serve_forever)
        self.thread.start()
        self.base = f'http://127.0.0.1:{self.server.server_port}'

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.temp.cleanup()

    def request(self, route, body=None, headers=None):
        request = Request(self.base + route,
                          data=json.dumps(body).encode() if body is not None else None,
                          headers=headers or {'Content-Type': 'application/json', 'X-Pure-Nav': '1'})
        try:
            response = urlopen(request, timeout=15)
        except HTTPError as error:
            response = error
        with response:
            return response.status, json.load(response)

    def test_catalog_and_native_validation(self):
        code, data = self.request('/api/parameters')
        self.assertEqual(code, 200)
        self.assertEqual(len(data['files']), 17)
        for key in CONFIGS:
            with self.subTest(key=key):
                body = self.store.read(key)
                code, data = self.request('/api/parameters/validate', body)
                self.assertEqual(code, 200, data)
                self.assertTrue(data['valid'])
                self.assertFalse(data['saved'])
        self.assertFalse((self.root / 'run/parameter_backups').exists())

    def test_invalid_and_duplicate_fields_never_write(self):
        initial = self.store.read('hik')
        for content in [initial['content'].replace('frame_rate: 30.0', 'frame_rate: -2'),
                        initial['content'] + '\nframe_rate: 10\n',
                        initial['content'] + '\nunknown_key: 1\n',
                        'invalid: [',
                        initial['content'].replace('gain: 3.0', 'gain: .nan')]:
            with self.subTest(content=content[-60:]):
                code, _ = self.request('/api/parameters/save', dict(initial, content=content))
                self.assertEqual(code, 400)
                self.assertEqual(self.store.read('hik'), initial)
        self.assertFalse((self.root / 'run/parameter_backups').exists())

    def test_save_backup_and_stale_revision(self):
        body = self.store.read('hik')
        old = body['content']
        body['content'] = old.replace('frame_rate: 30.0', 'frame_rate: 25.0')
        code, result = self.request('/api/parameters/validate', body)
        self.assertEqual(code, 200, result)
        self.assertIn('+frame_rate: 25.0', result['diff'])
        self.assertEqual(self.store.read('hik')['content'], old)
        code, result = self.request('/api/parameters/save', body)
        self.assertEqual(code, 200, result)
        self.assertTrue(result['saved'])
        self.assertEqual((self.root / result['backup']).read_text(), old)
        self.assertEqual(self.store.read('hik')['content'], body['content'])
        code, _ = self.request('/api/parameters/save', body)
        self.assertEqual(code, 409)
        current = self.store.read('hik')
        code, data = self.request('/api/parameters/save', current)
        self.assertEqual(code, 200)
        self.assertFalse(data['saved'])
        self.assertEqual(len(list((self.root / 'run/parameter_backups').iterdir())), 1)

    def test_module_identity_cross_fields_and_boundaries(self):
        for key, before, after in [('pointlio', 'algorithm: pointlio', 'algorithm: fasterlio'),
                                   ('navigation', 'max_range_m: 100', 'max_range_m: 0.1'),
                                   ('navigation', '../run/navigation.json', 'navigation.yaml'),
                                   ('rog_map', 'p_min: 0.12', 'p_min: 0.9'),
                                   ('omni_pid', 'translation_kp: 1.0', 'translation_kp: -1')]:
            with self.subTest(key=key):
                body = self.store.read(key)
                body['content'] = body['content'].replace(before, after)
                code, _ = self.request('/api/parameters/save', body)
                self.assertEqual(code, 400)
        body = self.store.read('hik')
        self.assertEqual(self.request('/api/parameters/save', body,
                                     {'Content-Type': 'application/json'})[0], 403)
        self.assertEqual(self.request('/api/parameters/save', body,
                                     {'Content-Type': 'application/json', 'X-Pure-Nav': '1',
                                      'Origin': 'http://evil.example'})[0], 403)
        self.assertEqual(self.request('/api/parameters?id=../../etc/passwd')[0], 400)
        body['content'] = 'x' * (256 * 1024 + 1)
        self.assertEqual(self.request('/api/parameters/save', body)[0], 400)
        path = self.root / CONFIGS['hik'][1]
        path.unlink()
        path.symlink_to(ROOT / CONFIGS['hik'][1])
        self.assertEqual(self.request('/api/parameters?id=hik')[0], 400)


if __name__ == '__main__':
    unittest.main()
