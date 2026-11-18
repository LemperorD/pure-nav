import os
import pathlib
import signal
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
print('supervisor lifecycle tests passed')
