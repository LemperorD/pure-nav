import os
import pathlib
import pty
import signal
import select
import subprocess
import sys
import tempfile
import time

binary = pathlib.Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory(prefix="pure-nav-supervisor-") as tmp:
    root = pathlib.Path(tmp)
    helper = root / "worker.py"
    helper.write_text('''import os, pathlib, sys, time
pathlib.Path(sys.argv[1]).write_text(str(os.getpid()))
if len(sys.argv) > 2: sys.exit(0)
while True: time.sleep(.05)
''')
    def config(names):
        text = 'version: 1\nprocesses:\n'
        for name, exits in names:
            args = [str(helper), str(root / name)] + (["exit"] if exits else [])
            import json
            text += f'  - name: {name}\n    executable: {sys.executable}\n    args: {json.dumps(args)}\n'
        path = root / 'process.yaml'
        path.write_text(text)
        return path
    def wait_file(name, process):
        deadline = time.monotonic() + 5
        while not (root / name).exists():
            assert process.poll() is None, "supervisor exited before child started"
            assert time.monotonic() < deadline, "child did not start"
            time.sleep(.01)
    def gone(name):
        pid = int((root / name).read_text())
        try: os.kill(pid, 0)
        except ProcessLookupError: return
        raise AssertionError(f'orphan process {pid}')
    path = config([('signal-child', False)])
    log_dir = root / 'logs'
    log_env = dict(os.environ, PURE_NAV_LOG_DIR=str(log_dir), PURE_NAV_LOG_LEVEL='debug')
    child = subprocess.Popen([str(binary), '--config', str(path)], env=log_env)
    try:
        wait_file('signal-child', child)
        child.send_signal(signal.SIGTERM)
        assert child.wait(timeout=6) == 0
        gone('signal-child')
        log_file = log_dir / f'pure_nav-{child.pid}.log'
        logged = log_file.read_text()
        assert '[INFO] [supervisor]' in logged
        assert 'started signal-child pid=' in logged
        assert 'all processes reaped' in logged
    finally:
        if child.poll() is None: child.kill(); child.wait()
    path = config([('peer', False), ('exiting', True)])
    child = subprocess.Popen([str(binary), '--config', str(path)])
    try:
        wait_file('peer', child)
        assert child.wait(timeout=6) == 1
        gone('peer')
    finally:
        if child.poll() is None: child.kill(); child.wait()
    # Validate all executables before starting any child.
    path = config([('never-started', False)])
    with path.open('a') as f:
        f.write('  - name: missing\n    executable: /nonexistent/pure-nav\n')
    assert subprocess.run([str(binary), '--config', str(path)], timeout=6).returncode == 1
    assert not (root / 'never-started').exists()
    # Structured config paths resolve beside the parent YAML, independent of cwd.
    import json
    receiver = root / 'receiver.py'
    received = root / 'received.json'
    receiver.write_text(f'#!{sys.executable}\n' +
        'import json, pathlib, sys, time\n' +
        f'pathlib.Path({str(received)!r}).write_text(json.dumps(sys.argv[1:]))\n' +
        'while True: time.sleep(.05)\n')
    receiver.chmod(0o700)
    child_config = root / 'child config.yaml'
    child_config.write_text('version: 1\n')
    path.write_text(json.dumps(dict(version=1, processes=[dict(
        name='receiver', executable=str(receiver), config=child_config.name)])))
    child = subprocess.Popen([str(binary), '--config', str(path)], cwd='/')
    try:
        wait_file('received.json', child)
        assert json.loads(received.read_text()) == ['--config', str(child_config)]
        child.send_signal(signal.SIGTERM)
        assert child.wait(timeout=6) == 0
    finally:
        if child.poll() is None: child.kill(); child.wait()
    received.unlink()
    child_config.unlink()
    assert subprocess.run([str(binary), '--config', str(path)], cwd='/', timeout=6).returncode == 1
    assert not received.exists()
    # Versionless process files support an explicit driver/simulation switch.
    path.write_text(json.dumps(dict(use_sim=True, processes=[
        dict(name='driver', executable='/must-not-start'),
        dict(name='simulation', executable=sys.executable, args=[str(helper), str(root / 'sim-child')])
    ])))
    child = subprocess.Popen([str(binary), '--config', str(path)], cwd='/')
    try:
        wait_file('sim-child', child)
        child.send_signal(signal.SIGTERM)
        assert child.wait(timeout=6) == 0
        gone('sim-child')
    finally:
        if child.poll() is None: child.kill(); child.wait()
    path.write_text(json.dumps(dict(use_sim=True, processes=[
        dict(name='simulation', executable=sys.executable, enabled=False)])))
    assert subprocess.run([str(binary), '--config', str(path)], timeout=6).returncode == 1
    path.write_text('version: 1\nprocesses: []\n')
    assert subprocess.run([str(binary), '--config', str(path)], timeout=6).returncode == 1
    # 同一应用错误在终端保持简洁，文件中保留源码位置和函数名。
    clean_env = {key: value for key, value in os.environ.items()
                 if not key.startswith('PURE_NAV_LOG_')}
    output_env = dict(clean_env, PURE_NAV_LOG_DIR=str(log_dir),
                      PURE_NAV_LOG_CONSOLE_LEVEL='error',
                      PURE_NAV_LOG_FILE_LEVEL='trace', PURE_NAV_LOG_COLOR='auto')
    missing_config = root / 'missing-process-config.yaml'
    result = subprocess.run([str(binary), '--config', str(missing_config)],
                            env=output_env, capture_output=True, text=True, timeout=6)
    assert result.returncode == 1
    assert result.stderr.startswith('[ERROR] ')
    assert result.stderr.count('\n') == 1
    assert '\x1b' not in result.stderr
    assert '[supervisor]' not in result.stderr
    assert '[pid=' not in result.stderr
    assert '[function=' not in result.stderr
    records = '\n'.join(path.read_text() for path in log_dir.glob('pure_nav-*.log'))
    assert 'pure_nav.cpp:' in records
    assert '[function=main]' in records
    assert '\x1b' not in records

    # 用伪终端验证 auto 模式确实启用颜色，而非仅测试强制颜色分支。
    master, slave = pty.openpty()
    try:
        result = subprocess.run([str(binary), '--config', str(missing_config)],
                                env=output_env, stdout=subprocess.PIPE,
                                stderr=slave, timeout=6)
        assert result.returncode == 1
        assert select.select([master], [], [], 2)[0], "terminal log missing"
        terminal = os.read(master, 4096)
        assert terminal.startswith(b'\x1b[1;31m[ERROR] ')
        assert terminal.endswith(b'\x1b[0m\r\n')
        assert b'[supervisor]' not in terminal
        assert b'[pid=' not in terminal
        assert b'[function=' not in terminal
    finally:
        os.close(slave)
        os.close(master)
print('supervisor lifecycle and log output tests passed')
