import json
import pathlib
import subprocess
import sys
import tempfile
binary = pathlib.Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory(prefix='pure-nav-driver-config-') as tmp:
    path = pathlib.Path(tmp) / 'driver.yaml'
    # 测试显式提供模块配置，不依赖用户当前实车配置。
    def run(config, expected):
        path.write_text(json.dumps(config))
        result = subprocess.run([str(binary), '--config', str(path), '--check-config'], cwd='/', timeout=5)
        assert (result.returncode == 0) == expected, config
    run(dict(modules=['serial']), True)
    run(dict(modules=['livox', 'serial']), True)
    run(dict(modules=['hik']), True)
    run(dict(modules=['livox', 'hik']), True)
    run(dict(modules=[]), False)
    run(dict(modules=['unknown']), False)
    run(dict(modules=['serial', 'serial']), False)
    run(dict(modules=['serial'], serial_config='elsewhere.yaml'), False)
    run(dict(version=2, modules=['serial']), False)
# CLI --baud must share the same whitelist as serial.yaml (including 460800/921600).
    path.write_text(json.dumps(dict(modules=['serial'])))
    for baud in ('460800', '921600'):
        result = subprocess.run(
            [str(binary), '--config', str(path), '--check-config',
             '--baud', baud],
            cwd='/', timeout=5, capture_output=True, text=True)
        if result.returncode != 0:
            raise SystemExit(f'--baud {baud} rejected: {result.stderr}')
    for baud in ('12345', '115200x'):
        result = subprocess.run(
            [str(binary), '--config', str(path), '--check-config',
             '--baud', baud],
            cwd='/', timeout=5, capture_output=True, text=True)
        if result.returncode == 0:
            raise SystemExit(f'--baud {baud} unexpectedly accepted')
print('driver module selection tests passed')
