"""使用 SDK 替身验证真实驱动进程的取帧/转换/发布/清理；不接触硬件。"""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

binary, viewer, mock, source_config = map(lambda s: str(Path(s).resolve()), sys.argv[1:5])
visual = '--visual' in sys.argv[5:]
with tempfile.TemporaryDirectory(prefix='pure-nav-hik-process-') as temp:
    root = Path(temp)
    shm_name = '/pure_nav_hik_process_' + str(os.getpid())
    camera = root / 'hik.yaml'
    text = Path(source_config).read_text()
    overrides = dict(shm_name=shm_name, max_frame_bytes='16384', transport='usb',
                     serial_number='""', camera_ip='""', device_index='0',
                     trigger_mode='false', pixel_format='""')
    lines = []
    for line in text.splitlines():
        key = line.split(':', 1)[0].strip()
        lines.append(f'{key}: {overrides[key]}' if key in overrides else line)
    camera.write_text('\n'.join(lines) + '\n')
    selection = root / 'driver.yaml'
    selection.write_text('modules: [hik]\n')
    lidar = root / 'livox.yaml'
    sdk_json = Path(source_config).parent / 'livox_mid360.json'
    lidar.write_text(f'version: 1\nsdk_config: {sdk_json}\n'
                     f'shm_name: {shm_name}_absent_lidar\nshm_capacity: 8\n'
                     'point_cloud: true\nimu: true\nverbose: false\n')
    base_env = dict(os.environ, LD_PRELOAD=mock)
    driver_args = [binary, '--config', str(selection), '--hik', str(camera)]
    viewer_args = [viewer, '--driver-config', str(selection), '--camera-config', str(camera)]

    def start(mode=''):
        env = dict(base_env, PURE_NAV_MVS_TEST_FAIL=mode)
        process = subprocess.Popen(driver_args, env=env, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, text=True)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise AssertionError(process.communicate()[0])
            if Path('/dev/shm' + shm_name).exists():
                return process
            time.sleep(.01)
        process.kill()
        raise AssertionError('driver did not create image shared memory')

    def stop(process):
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
        output = process.communicate(timeout=5)[0]
        assert process.returncode == 0, output
        assert not Path('/dev/shm' + shm_name).exists(), 'shared memory leaked'

    process = start()
    try:
        result = subprocess.run(viewer_args + ['--headless', '--duration', '.8'],
                                capture_output=True, text=True, timeout=5)
        assert result.returncode == 0, result.stdout + result.stderr
        assert 'RGB8=65x48 bytes=9360' in result.stdout, result.stdout
        assert 'images=0 ' not in result.stdout.splitlines()[-1], result.stdout
        if visual:
            env = dict(os.environ, PANGOLIN_WINDOW_URI='headless://',
                       EGL_PLATFORM='surfaceless', LIBGL_ALWAYS_SOFTWARE='1')
            # 相机单独显示和相机/雷达并排两种布局；后者故意缺少雷达输入，应返回 1。
            for modules in ['hik', 'livox,hik']:
                image = Path('/tmp') / ('pure-nav-hik-ui-' + modules.replace(',', '-') + '.png')
                args = [viewer, '--modules', modules, '--camera-config', str(camera),
                        '--config', str(lidar),
                        '--duration', '1.4', '--screenshot', str(image)]
                run = subprocess.run(args, env=env, capture_output=True, text=True, timeout=8)
                assert run.returncode == (0 if modules == 'hik' else 1), run.stdout + run.stderr
                assert image.exists() and image.stat().st_size > 100, run.stderr
                print('UI screenshot:', image)
    finally:
        stop(process)

    usb_text = camera.read_text()
    camera.write_text(usb_text.replace('transport: usb', 'transport: gige')
                      .replace('camera_ip: ""', 'camera_ip: 192.168.1.100')
                      .replace('serial_number: ""', 'serial_number: TEST_HIK_01'))
    process = start()
    try:
        result = subprocess.run(viewer_args + ['--headless', '--duration', '.7'],
                                capture_output=True, text=True, timeout=5)
        assert result.returncode == 0 and 'RGB8=65x48' in result.stdout, result.stdout + result.stderr
    finally:
        stop(process)
        camera.write_text(usb_text)

    for mode in ['gain_auto_unavailable', 'gain_auto_absent', 'gain_auto_off']:
        process = start(mode)
        try:
            result = subprocess.run(viewer_args + ['--headless', '--duration', '.6'],
                                    capture_output=True, text=True, timeout=5)
            assert result.returncode == 0 and 'RGB8=65x48' in result.stdout, (mode, result.stdout, result.stderr)
        finally:
            stop(process)

    for mode in ['no_device', 'configure', 'convert', 'gain_auto_on',
                 'gain_auto_writable_error', 'gain_manual_fail']:
        result = subprocess.run(driver_args, env=dict(base_env, PURE_NAV_MVS_TEST_FAIL=mode),
                                capture_output=True, text=True, timeout=5)
        assert result.returncode == 1, (mode, result.stdout, result.stderr)
        assert not Path('/dev/shm' + shm_name).exists(), mode + ' leaked shared memory'

    process = start('timeout')
    try:
        result = subprocess.run(viewer_args + ['--headless', '--duration', '.65'],
                                capture_output=True, text=True, timeout=5)
        assert result.returncode == 1 and 'images=0' in result.stdout, result.stdout
        assert process.poll() is None, 'capture timeout must allow waiting for trigger'
    finally:
        stop(process)
print('Hik SDK lifecycle, RGB8 publication and UI consumer passed')
