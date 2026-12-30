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
from parameter_fields import patch_fields
import yaml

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
        if body is not None and 'content' in body:
            body = {key: value for key, value in body.items() if key != 'fields'}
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
        self.assertEqual(len(data['files']), len(CONFIGS))
        for key in CONFIGS:
            with self.subTest(key=key):
                body = self.store.read(key)
                code, data = self.request('/api/parameters/validate', body)
                self.assertEqual(code, 200, data)
                self.assertTrue(data['valid'])
                self.assertFalse(data['saved'])
        self.assertFalse((self.root / 'run/parameter_backups').exists())

    def form_body(self, key, path, value):
        data = self.store.read(key)
        field = next(f for f in data['fields'] if f['path'] == path)
        return dict(id=key, revision=data['revision'], values={field['id']: value})

    def test_form_field_types_and_save(self):
        data = self.store.read('hik')
        fields = {f['path'][-1]: f for f in data['fields']}
        self.assertEqual(fields['frame_rate']['type'], 'number')
        self.assertEqual(fields['frame_rate']['unit'], 'fps')
        self.assertEqual(fields['trigger_mode']['type'], 'boolean')
        self.assertEqual(fields['transport']['options'][0]['value'], 'usb')
        self.assertTrue(fields['version']['readonly'])
        nav = self.store.read('navigation')
        frequency = next(f for f in nav['fields'] if f['path'] == ['scheduling', 'decision_hz'])
        self.assertEqual(frequency['type'], 'number')
        original = data['content']
        body = self.form_body('hik', ['frame_rate'], 25.5)
        code, result = self.request('/api/parameters/save', body)
        self.assertEqual(code, 200, result)
        self.assertTrue(result['saved'])
        self.assertEqual(self.store.read('hik')['content'],
                         original.replace('frame_rate: 30.0', 'frame_rate: 25.5'))
        self.assertEqual((self.root / result['backup']).read_text(), original)
        self.assertEqual(self.request('/api/parameters/save', body)[0], 409)

    def test_pct_planner_form(self):
        body = self.form_body('navigation', ['algorithms', 'planner'], 'pct')
        code, result = self.request('/api/parameters/validate', body)
        self.assertEqual(code, 200, result)
        body = self.form_body('pct', ['cruise_speed_mps'], 0)
        self.assertEqual(self.request('/api/parameters/validate', body)[0], 400)

    def test_mppi_planner_form(self):
        key = 'grid_esdf_mppi'
        body = self.form_body('navigation', ['algorithms', 'planner'], key)
        code, result = self.request('/api/parameters/validate', body)
        self.assertEqual(code, 200, result)
        fields = {f['path'][-1]: f for f in self.store.read(key)['fields']}
        self.assertEqual(fields['mppi_samples']['type'], 'integer')
        self.assertEqual(fields['mppi_iterations']['type'], 'integer')
        self.assertEqual(fields['mppi_temperature']['type'], 'number')
        self.assertEqual(fields['mppi_noise_std_mps']['unit'], 'm/s')
        for name, value in [('mppi_samples', 1.5), ('mppi_samples', 1), ('mppi_samples', 4097),
                            ('mppi_iterations', 0), ('mppi_iterations', 11),
                            ('mppi_temperature', 0), ('mppi_noise_std_mps', -0.1)]:
            with self.subTest(field=name):
                body = self.form_body(key, [name], value)
                self.assertEqual(self.request('/api/parameters/validate', body)[0], 400)

    def test_minco_opt_planner_form(self):
        key = 'grid_esdf_minco_opt'
        body = self.form_body('navigation', ['algorithms', 'planner'], key)
        code, result = self.request('/api/parameters/validate', body)
        self.assertEqual(code, 200, result)
        fields = {f['path'][-1]: f for f in self.store.read(key)['fields']}
        self.assertEqual(fields['shape_iterations']['type'], 'integer')
        self.assertEqual(fields['max_acceleration_mps2']['type'], 'number')
        self.assertEqual(fields['max_acceleration_mps2']['unit'], 'm/s²')
        for name, value in [
            ('max_acceleration_mps2', 0), ('safe_distance_m', -1),
            ('shape_iterations', 0), ('refine_iterations', 20001),
            ('integral_samples', 65), ('time_resolution_s', 0.01),
            ('max_waypoints', 2), ('obstacle_weight', -1),
            ('feasibility_weight', -1), ('time_weight', -1)
        ]:
            with self.subTest(field=name):
                body = self.form_body(key, [name], value)
                self.assertEqual(self.request('/api/parameters/validate', body)[0], 400)

    def test_neural_detector_forms(self):
        for backend in ('cuda', 'onnxruntime', 'openvino'):
            with self.subTest(backend=backend):
                body = self.form_body('autoaim', ['algorithms', 'detector'], backend)
                code, result = self.request('/api/parameters/validate', body)
                self.assertEqual(code, 200, result)
                fields = {f['path'][-1]: f for f in self.store.read(backend)['fields']}
                self.assertEqual(fields['input_width']['type'], 'integer')
                self.assertEqual(fields['input_scale']['type'], 'number')
                self.assertEqual(fields['target_color']['options'][0]['value'], -1)
                body = self.form_body(backend, ['input_scale'], 0)
                code, _ = self.request('/api/parameters/validate', body)
                self.assertEqual(code, 400)

    def test_vehicle_tracker_form_and_geometry_gate_validation(self):
        body = self.form_body('autoaim', ['algorithms', 'predictor'], 'vehicle_ekf')
        code, result = self.request('/api/parameters/validate', body)
        self.assertEqual(code, 200, result)
        fields = {tuple(f['path']): f for f in self.store.read('vehicle_ekf')['fields']}
        self.assertEqual(fields[('filter', 'min_geometry_observations')]['type'], 'integer')
        self.assertEqual(fields[('filter', 'radius_ready_std_m')]['unit'], 'm')
        body = self.form_body('vehicle_ekf', ['filter', 'gate_yaw_rad'], 1.6)
        code, result = self.request('/api/parameters/validate', body)
        self.assertEqual(code, 400, result)

    def test_gimbal_controller_forms(self):
        for backend in ('gimbal_pid', 'gimbal_mpc'):
            with self.subTest(backend=backend):
                body = self.form_body('autoaim', ['algorithms', 'gimbal'], backend)
                code, result = self.request('/api/parameters/validate', body)
                self.assertEqual(code, 200, result)
                fields = {tuple(f['path']): f for f in self.store.read(backend)['fields']}
                self.assertEqual(fields[('control', 'max_yaw_rate_rps')]['unit'], 'rad/s')
                self.assertEqual(fields[('control', 'max_feedback_age_s')]['unit'], 's')
                body = self.form_body(backend, ['control', 'max_yaw_rate_rps'], -1)
                self.assertEqual(self.request('/api/parameters/validate', body)[0], 400)
                path = ['pid', 'yaw', 'kp'] if backend == 'gimbal_pid' else ['mpc', 'angle_weight']
                body = self.form_body(backend, path, 12.0)
                code, result = self.request('/api/parameters/save', body)
                self.assertEqual(code, 200, result)
                self.assertTrue(result['saved'])

    def test_ballistic_gimbal_form(self):
        backend = 'gimbal_ballistic'
        body = self.form_body('autoaim', ['algorithms', 'gimbal'], backend)
        code, result = self.request('/api/parameters/validate', body)
        self.assertEqual(code, 200, result)
        fields = {tuple(f['path']): f for f in self.store.read(backend)['fields']}
        self.assertEqual(fields[('ballistics', 'initial_speed_mps')]['unit'], 'm/s')
        self.assertEqual(fields[('ballistics', 'fire_tolerance_rad')]['unit'], 'rad')
        self.assertEqual(fields[('ballistics', 'muzzle_offset_m')]['type'], 'vector')
        body = self.form_body(backend, ['ballistics', 'initial_speed_mps'], 0)
        self.assertEqual(self.request('/api/parameters/validate', body)[0], 400)
        body = self.form_body(backend, ['ballistics', 'initial_speed_mps'], 30.0)
        code, result = self.request('/api/parameters/save', body)
        self.assertEqual(code, 200, result)
        self.assertTrue(result['saved'])

    def test_form_rejects_wrong_types_options_and_readonly(self):
        for path, value in [(['frame_rate'], '25'), (['device_index'], 1.5),
                            (['trigger_mode'], 'false'), (['frame_rate'], -1),
                            (['transport'], 'invalid'), (['version'], 2)]:
            with self.subTest(path=path):
                original = self.store.read('hik')['content']
                code, _ = self.request('/api/parameters/save', self.form_body('hik', path, value))
                self.assertEqual(code, 400)
                self.assertEqual(self.store.read('hik')['content'], original)
        body = self.form_body('hik', ['gain'], 4)
        body['values'] = {'["../../etc/passwd"]': 1}
        self.assertEqual(self.request('/api/parameters/save', body)[0], 400)

    def test_form_vector_boolean_and_module_list(self):
        body = self.form_body('pointlio', ['frames', 'initial_pose', 'position_m'], [1.5, -2, 0])
        code, result = self.request('/api/parameters/save', body)
        self.assertEqual(code, 200, result)
        saved = yaml.safe_load(self.store.read('pointlio')['content'])
        self.assertEqual(saved['frames']['initial_pose']['position_m'], [1.5, -2, 0])
        self.assertEqual(saved['imu']['gravity_mps2'], 9.80665)
        self.assertIn('# MID360 LiDAR', self.store.read('pointlio')['content'])
        for key, path, value in [('navigation', ['scheduling', 'decision_hz'], 10.5),
                                 ('hik', ['trigger_mode'], True),
                                 ('driver', ['modules'], ['hik', 'serial'])]:
            code, result = self.request('/api/parameters/save', self.form_body(key, path, value))
            self.assertEqual(code, 200, result)
            self.assertTrue(result['saved'])

    def test_patch_preserves_block_boundaries_comments_and_string_semantics(self):
        text = 'outer:\n  scans:\n  - "one" # 保留注释\n  - "two"\n  next: 3 # 后续参数\n'
        key = '["outer","scans"]'
        result = patch_fields(text, 'navigation', {key: ['first', 'two']})
        self.assertIn('# 保留注释', result)
        self.assertEqual(yaml.safe_load(result)['outer']['next'], 3)
        result = patch_fields(text, 'navigation', {key: ['new']})
        self.assertEqual(yaml.safe_load(result)['outer'], {'scans': ['new'], 'next': 3})
        text = 'pixel_format: "" # 提示\ntransport: usb\n'
        result = patch_fields(text, 'hik', {'["pixel_format"]': 'false: # value\nnew: 5'})
        self.assertEqual(yaml.safe_load(result)['pixel_format'], 'false: # value\nnew: 5')
        self.assertEqual(yaml.safe_load(result)['transport'], 'usb')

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
