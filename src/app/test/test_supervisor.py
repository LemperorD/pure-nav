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
    child = subprocess.Popen([str(binary), '--config', str(path)])
    try:
        wait_file('signal-child', child)
        child.send_signal(signal.SIGTERM)
        assert child.wait(timeout=6) == 0
        gone('signal-child')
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
    path.write_text('version: 1\nprocesses: []\n')
    assert subprocess.run([str(binary), '--config', str(path)], timeout=6).returncode == 1
print('supervisor lifecycle tests passed')
