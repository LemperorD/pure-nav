#!/usr/bin/env python3
"""无第三方依赖的局域网调试服务，只暴露固定资源和只读快照。"""
import argparse
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import socket
import struct
import fcntl
from pathlib import Path
import time
from urllib.parse import urlsplit

MAX_SNAPSHOT_BYTES = 8 * 1024 * 1024
ASSETS = {"/": ("index.html", "text/html; charset=utf-8"),
          "/app.js": ("app.js", "text/javascript; charset=utf-8"),
          "/style.css": ("style.css", "text/css; charset=utf-8")}


def access_urls(host, port):
    if host != "0.0.0.0":
        return [f"http://{host}:{port}"]
    addresses = {"127.0.0.1"}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        for _, name in socket.if_nameindex():
            try:
                info = fcntl.ioctl(sock.fileno(), 0x8915,
                                   struct.pack("256s", name.encode()[:15]))
                addresses.add(socket.inet_ntoa(info[20:24]))
            except OSError:
                continue
    return [f"http://{ip}:{port}" for ip in sorted(addresses)]


def load_snapshot(path):
    """拒绝截断、非标准 JSON 和不兼容版本，不把旧帧冒充实时帧。"""
    with path.open("rb") as source:
        raw = source.read(MAX_SNAPSHOT_BYTES + 1)
    if len(raw) > MAX_SNAPSHOT_BYTES:
        raise ValueError("snapshot too large")
    def reject_constant(value):
        raise ValueError("non-finite JSON number: " + value)
    data = json.loads(raw, parse_constant=reject_constant)
    if not isinstance(data, dict) or data.get("version") != 1:
        raise ValueError("unsupported snapshot version")
    if (not isinstance(data.get("published_ms"), (int, float))
            or not math.isfinite(data["published_ms"])):
        raise ValueError("missing publication time")
    state_age = data.get("state_age_ms", 0)
    if not isinstance(state_age, (int, float)) or not math.isfinite(state_age) or state_age < 0:
        raise ValueError("invalid state age")
    state = data.get("state")
    if not isinstance(state, dict) or not isinstance(state.get("position"), list):
        raise ValueError("missing state")
    for name in ("map", "global_route", "trajectory"):
        layer = data.get(name)
        if not isinstance(layer, dict) or not isinstance(layer.get("points"), list):
            raise ValueError("missing layer: " + name)
    data["age_ms"] = max(0, time.time() * 1000 - data["published_ms"])
    data["stale"] = data["age_ms"] + state_age > 3000
    return data


class Handler(BaseHTTPRequestHandler):
    def __init__(self, *args, snapshot, **kwargs):
        self.snapshot = snapshot
        super().__init__(*args, **kwargs)

    def respond(self, status, body, content_type):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; style-src 'self'; script-src 'self'; "
                         "connect-src 'self'; object-src 'none'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        route = urlsplit(self.path).path
        if route == "/api/snapshot":
            try:
                data = load_snapshot(self.snapshot)
                status = 200
            except (OSError, ValueError, TypeError, RecursionError):
                data = {"error": "快照尚未就绪或格式无效，请检查导航进程与快照路径。"}
                status = 503
            self.respond(status, json.dumps(data, ensure_ascii=False,
                                           allow_nan=False).encode(),
                         "application/json; charset=utf-8")
        elif route in ASSETS:
            name, content_type = ASSETS[route]
            self.respond(200, Path(__file__).with_name(name).read_bytes(), content_type)
        else:
            self.respond(404, b"Not found", "text/plain")

    def log_message(self, fmt, *args):
        # 5 Hz 轮询不逐帧写日志，错误保留 HTTP 状态供客户端显示。
        if args and str(args[1]) not in ("200", "503"):
            super().log_message(fmt, *args)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot", type=Path, required=True)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("port must be in [1,65535]")
    server = ThreadingHTTPServer((args.host, args.port),
                                partial(Handler, snapshot=args.snapshot))
    server.daemon_threads = True
    print(f"Navigation debug listening on {args.host}:{server.server_port}", flush=True)
    for url in access_urls(args.host, server.server_port):
        print(f"  Open: {url}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
