import json
import pathlib
import subprocess
import sys
import tempfile

binary = pathlib.Path(sys.argv[1]).resolve()
# The default YAML is found even when cwd is unrelated; check opens no devices.
subprocess.run([str(binary), '--check-config'], cwd='/', check=True, timeout=5)
with tempfile.TemporaryDirectory(prefix='pure-nav-driver-config-') as tmp:
    root = pathlib.Path(tmp)
    path = root / 'driver.yaml'
    def run(config, expected):
        path.write_text(json.dumps(config))
        result = subprocess.run([str(binary), '--config', str(path), '--check-config'],
                                cwd='/', timeout=5)
        assert (result.returncode == 0) == expected, config
    serial = dict(enabled=True, device='/dev/not-opened-during-check', baud=57600,
                  shm_name='/pure_nav_config_test', capacity=32)
    run(dict(version=1, serial=serial), True)
    run(dict(version=1, serial={**serial, 'baud': 12345}), False)
    run(dict(version=1, serial={**serial, 'capacity': -1}), False)
    run(dict(version=1, serial={**serial, 'shm_name': 'invalid'}), False)
    run(dict(version=1, serial={**serial, 'enabled': False}), False)
    run(dict(version=1, serial={**serial, 'baudd': 115200}), False)
    sdk = root / 'sdk.json'
    sdk.write_text('{}')
    run(dict(version=1, livox=dict(enabled=True, sdk_config=sdk.name)), True)
    sdk.unlink()
    run(dict(version=1, livox=dict(enabled=True, sdk_config=sdk.name)), False)
print('driver YAML validation tests passed')
