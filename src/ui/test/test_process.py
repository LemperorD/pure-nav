#!/usr/bin/env python3
"""可选 EGL 离屏集成检查：两端同时存活、端口冲突退出及信号回收。"""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
from urllib.request import urlopen


def free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def run(binary):
    with tempfile.TemporaryDirectory(prefix="pure-nav-ui-process-") as temp:
        root = Path(temp)
        header = dict(frame=1, stamp_ns="1", sequence="1", session="1")
        route = dict(header, status=0, valid_until_ns="0", task_id="0", points=[])
        data = dict(version=1, published_ms=int(time.time() * 1000), state_age_ms=0,
                    state=dict(header, status=1, valid_until_ns="2",
                               position=[0, 0, 0], orientation=[0, 0, 0, 1], velocity=[0, 0, 0]),
                    map=dict(header, points=[[0, 0, 0]]), global_route=route, trajectory=route)
        (root / "state.json").write_text(json.dumps(data))
        config = root / "ui.yaml"
        port = free_port()
        config.write_text(f"snapshot: state.json\nvisual: {{enabled: true}}\n"
                          f"web: {{enabled: true, host: 127.0.0.1, port: {port}}}\n")
        env = dict(os.environ, PANGOLIN_WINDOW_URI="headless://",
                   EGL_PLATFORM="surfaceless", LIBGL_ALWAYS_SOFTWARE="1")
        process = subprocess.Popen([binary, "--config", str(config)], env=env,
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                   start_new_session=True)
        try:
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError("UI exited during startup: " + process.communicate()[0])
                try:
                    with urlopen(f"http://127.0.0.1:{port}/api/snapshot", timeout=.5) as response:
                        assert json.load(response)["version"] == 1
                    break
                except OSError:
                    time.sleep(.05)
            else:
                raise RuntimeError("Web service did not start")
            # Web 已就绪后仍须确认 Pangolin 初始化完成并维持绘制循环。
            time.sleep(1)
            assert process.poll() is None, process.communicate()[0]
            # 主进程向整个进程组发信号，Web 也会同时收到；不能误报端口故障。
            os.killpg(process.pid, signal.SIGTERM)
            output = process.communicate(timeout=5)[0]
            assert process.returncode == 0, f"exit={process.returncode}: {output}"
            with socket.socket() as sock:
                assert sock.connect_ex(("127.0.0.1", port)) != 0, "Web child leaked"
            # 固定端口冲突必须使两端统一退出，不能留下只有本地窗口的半启动状态。
            with socket.socket() as blocker:
                blocker.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                blocker.bind(("127.0.0.1", port))
                blocker.listen()
                failed = subprocess.run([binary, "--config", str(config)], env=env,
                                        capture_output=True, text=True, timeout=10)
                assert failed.returncode != 0, "port conflict ignored"
        finally:
            if process.poll() is None:
                process.terminate()
                process.communicate(timeout=5)
    print("UI dual-view lifecycle passed")


if __name__ == "__main__":
    run(str(Path(sys.argv[1]).resolve()))
