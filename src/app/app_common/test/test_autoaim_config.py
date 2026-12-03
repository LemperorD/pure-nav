#!/usr/bin/env python3
"""验证自瞄进程与 UI 使用相同的配置规则，校验时不加载设备。"""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

PROCESS, VALIDATOR = (Path(arg).resolve() for arg in sys.argv[1:3])
del sys.argv[1:]

CONFIG = """version: 1
algorithms:
  detector: color_detector
  predictor: constant_velocity
  gimbal: gimbal
backend: ""
"""


class AutoAimConfigTest(unittest.TestCase):
    def check_config(self, content, valid):
        with tempfile.TemporaryDirectory(prefix='pure-nav-autoaim-') as directory:
            path = Path(directory) / 'autoaim.yaml'
            path.write_text(content)
            commands = [
                [str(PROCESS), '--config', str(path), '--check-config'],
                [str(VALIDATOR), 'autoaim', str(path)],
            ]
            for command in commands:
                with self.subTest(program=command[0]):
                    result = subprocess.run(command, cwd=directory,
                                            capture_output=True, text=True,
                                            timeout=10)
                    self.assertEqual(result.returncode, 0 if valid else 1,
                                     result.stdout + result.stderr)

    def test_valid_configs_need_no_device_backend(self):
        for content in [CONFIG, CONFIG.replace('version: 1\n', ''),
                        CONFIG.replace('backend: ""', 'backend: lib/device.so')]:
            with self.subTest(content=content):
                self.check_config(content, True)

    def test_debug_snapshot_path(self):
        self.check_config(CONFIG + 'debug_snapshot: ../run/autoaim.json\n', True)
        self.check_config(CONFIG + 'debug_snapshot: ""\n', True)
        self.check_config(CONFIG + 'debug_snapshot: []\n', False)

    def test_neural_detectors_can_validate_without_loading_models(self):
        for algorithm in ('cuda', 'onnxruntime', 'openvino'):
            with self.subTest(algorithm=algorithm):
                self.check_config(CONFIG.replace('color_detector', algorithm), True)

    def test_vehicle_tracker_can_validate_without_camera(self):
        self.check_config(CONFIG.replace('predictor: constant_velocity',
                                         'predictor: vehicle_ekf'), True)

    def test_parallel_special_targets(self):
        special = CONFIG + "special_targets:\n  enabled: true\n  rune_detector: rune_onnxruntime\n"
        self.check_config(special, True)
        self.check_config(special.replace('rune_onnxruntime', 'rune_openvino'), True)
        self.check_config(special.replace('rune_onnxruntime', 'onnxruntime'), False)
        self.check_config(special.replace('predictor: constant_velocity', 'predictor: outpost'), False)
        self.check_config(special.replace('enabled: true', 'enabled: []'), False)
        self.check_config(special.replace('enabled: true', 'enabled: false').replace(
            'predictor: constant_velocity', 'predictor: outpost'), True)
        self.check_config(special.replace('  enabled: true', '  unknown: true\n  enabled: true'), False)
        for algorithm in ('outpost', 'rune_small', 'rune_large'):
            self.check_config(CONFIG.replace('predictor: constant_velocity',
                                             'predictor: ' + algorithm), True)

    def test_invalid_configs_are_rejected_by_both_entry_points(self):
        for content in [
            CONFIG.replace('version: 1', 'version: 2'),
            CONFIG + 'unknown_key: 1\n',
            CONFIG + 'backend: duplicate.so\n',
            CONFIG.replace('backend: ""\n', ''),
            CONFIG.replace('backend: ""', 'backend: []'),
            CONFIG.replace('  detector: color_detector\n', ''),
            CONFIG.replace('  detector: color_detector', '  detector: unknown'),
            CONFIG.replace('  predictor: constant_velocity', '  predictor: unknown'),
            CONFIG.replace('  gimbal: gimbal', '  gimbal: unknown'),
            CONFIG.replace('algorithms:', 'algorithms:\n  extra: value'),
            'algorithms: [',
            '[]',
        ]:
            with self.subTest(content=content):
                self.check_config(content, False)


if __name__ == '__main__':
    unittest.main()
