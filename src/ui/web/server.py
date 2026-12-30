#!/usr/bin/env python3
"""局域网导航/自瞄调试服务，提供独立工作台及参数表单。"""
import argparse
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import gzip
import math
import os
import tempfile
import threading
import signal
import socket
import struct
import fcntl
from pathlib import Path
import time
from urllib.parse import urlsplit, parse_qs
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
from prior_map import load_prior_map
from parameters import ParameterStore, ConflictError, MAX_CONFIG_BYTES

GOAL_INIT_LOCK = threading.Lock()
SNAPSHOT_CACHE_LOCK = threading.Lock()
SNAPSHOT_CACHE = {}
MAX_SNAPSHOT_BYTES = 8 * 1024 * 1024
ASSETS = {"/": ("index.html", "text/html; charset=utf-8"),
          "/parameters": ("parameters.html", "text/html; charset=utf-8"),
          "/parameters.js": ("parameters.js", "text/javascript; charset=utf-8"),
          "/parameters.css": ("parameters.css", "text/css; charset=utf-8"),
          "/scene.js": ("scene.js", "text/javascript; charset=utf-8"),
          "/app.js": ("app.js", "text/javascript; charset=utf-8"),
          "/workbench.css": ("workbench.css", "text/css; charset=utf-8"),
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


def load_recent_logs(snapshot_path, limit=60):
    """读取本地最新全量日志尾部，供网页端模块运行结果面板展示。"""
    candidates = []
    snap_parent = Path(snapshot_path).resolve().parent
    for log_dir in (snap_parent / "logs", Path.cwd() / "run" / "logs"):
        if not log_dir.is_dir():
            continue
        for latest in sorted(log_dir.glob("*-latest.log")):
            candidates.append(latest)
        if not candidates:
            logs = sorted(log_dir.glob("*.log"), key=lambda p: p.stat().st_mtime, reverse=True)
            candidates.extend(logs[:2])
        if candidates:
            break
    if not candidates:
        return {"file": "", "records": []}
    target = candidates[0]
    try:
        lines = target.read_text(encoding="utf-8", errors="replace").splitlines()[-limit:]
    except OSError:
        return {"file": str(target), "records": []}
    records = []
    for line in lines:
        # Format: 2026-12-27T02:30:00.123+0800 [INFO] [component] [pid=...] ... message
        parts = line.split("] ", 4)
        if len(parts) >= 4 and "[" in parts[0]:
            ts_part, lvl = parts[0].split(" [", 1)
            comp = parts[1].lstrip("[")
            msg = parts[-1]
            records.append({"time": ts_part[11:19] if len(ts_part) >= 19 else ts_part,
                            "level": lvl.strip(), "component": comp.strip(), "message": msg})
        elif line.strip():
            records.append({"time": "--:--:--", "level": "INFO", "component": "log", "message": line.strip()})
    return {"file": str(target), "records": records}


def load_snapshot(path, workspace="navigation"):
    """拒绝截断、非标准 JSON 和不兼容版本，不把旧帧冒充实时帧。"""
    stat = path.stat()
    cache_key = (str(path), workspace)
    sig = (stat.st_mtime_ns, stat.st_size)
    with SNAPSHOT_CACHE_LOCK:
        cached = SNAPSHOT_CACHE.get(cache_key)
    if cached and cached[0] == sig:
        data = dict(cached[1])
        state_age = data.get("state_age_ms", 0)
        data["age_ms"] = max(0, time.time() * 1000 - data["published_ms"])
        data["stale"] = data["age_ms"] + state_age > 3000
        return data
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
    if workspace == "autoaim":
        if (data.get("kind") != "autoaim" or not isinstance(data.get("image"), dict)
                or not isinstance(data.get("detections"), list)
                or not isinstance(data.get("prediction"), dict)
                or not isinstance(data.get("solution"), dict)):
            raise ValueError("invalid autoaim snapshot")
        with SNAPSHOT_CACHE_LOCK:
            SNAPSHOT_CACHE[cache_key] = (sig, dict(data))
        data["age_ms"] = max(0, time.time() * 1000 - data["published_ms"])
        data["stale"] = data["age_ms"] + state_age > 3000
        return data
    state = data.get("state")
    if not isinstance(state, dict) or not isinstance(state.get("position"), list):
        raise ValueError("missing state")
    for name in ("map", "global_route", "trajectory"):
        layer = data.get(name)
        if not isinstance(layer, dict) or not isinstance(layer.get("points"), list):
            raise ValueError("missing layer: " + name)
    with SNAPSHOT_CACHE_LOCK:
        SNAPSHOT_CACHE[cache_key] = (sig, dict(data))
    data["age_ms"] = max(0, time.time() * 1000 - data["published_ms"])
    data["stale"] = data["age_ms"] + state_age > 3000
    return data


class Handler(BaseHTTPRequestHandler):
    def __init__(self, *args, snapshot, parameters=None, workspace="navigation", prior_map=None, **kwargs):
        self.prior_map = prior_map
        self.snapshot = snapshot
        self.workspace = workspace
        self.parameters = parameters
        # Tests and embedded users may supply a plain ThreadingHTTPServer.
        # A class-level initialization lock avoids first-request races.
        with GOAL_INIT_LOCK:
            if not hasattr(args[2], "goal_lock"):
                args[2].goal_lock = threading.Lock()
                args[2].last_goal_id = 0
        super().__init__(*args, **kwargs)

    def respond(self, status, body, content_type):
        compressed = False
        encodings = [part.strip() for part in self.headers.get("Accept-Encoding", "").split(",")]
        if len(body) > 1024 and "gzip" in encodings:
            body = gzip.compress(body, compresslevel=1)
            compressed = True
        self.send_response(status)
        self.send_header("Vary", "Accept-Encoding")
        if compressed:
            self.send_header("Content-Encoding", "gzip")
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; style-src 'self'; script-src 'self'; "
                         "connect-src 'self'; img-src 'self' data:; object-src 'none'; frame-ancestors 'none'")
        try:
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            # 页面切换时浏览器会取消仍在进行的快照请求。
            self.close_connection = True

    def parameter_response(self, status, data):
        self.respond(status, json.dumps(data, ensure_ascii=False, allow_nan=False).encode(),
                     "application/json; charset=utf-8")

    def parameter_post(self, route):
        if self.parameters is None:
            self.parameter_response(503, {"error": "参数服务未启用"})
            return
        try:
            if (self.headers.get("X-Pure-Nav") != "1"
                    or self.headers.get_content_type() != "application/json"
                    or self.headers.get("Transfer-Encoding") is not None):
                self.parameter_response(403, {"error": "需要 JSON 和 X-Pure-Nav 请求头"})
                return
            origin = self.headers.get("Origin")
            if origin and origin != "http://" + self.headers.get("Host", ""):
                self.parameter_response(403, {"error": "拒绝跨来源保存"})
                return
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= MAX_CONFIG_BYTES * 6 + 4096:
                raise ValueError("请求体大小无效")
            request = json.loads(self.rfile.read(length))
            self.parameter_response(200, self.parameters.update(
                request, save=route == "/api/parameters/save"))
        except ConflictError as error:
            self.parameter_response(409, {"error": str(error)})
        except (ValueError, TypeError, KeyError, RecursionError) as error:
            self.parameter_response(400, {"error": str(error)})
        except (OSError, RuntimeError) as error:
            self.parameter_response(503, {"error": str(error)})

    def do_POST(self):
        route = urlsplit(self.path).path
        if route in ("/api/parameters/validate", "/api/parameters/save"):
            self.parameter_post(route)
            return
        if self.workspace != "navigation" or route not in ("/api/goal", "/api/motion"):
            self.respond(404, b"Not found", "text/plain")
            return
        try:
            # Custom header + JSON prevent cross-origin form submissions.
            if (self.headers.get("X-Pure-Nav") != "1"
                    or self.headers.get_content_type() != "application/json"
                    or self.headers.get("Transfer-Encoding") is not None):
                self.respond(403, b"JSON and X-Pure-Nav required", "text/plain")
                return
            origin = self.headers.get("Origin")
            if origin and origin != "http://" + self.headers.get("Host", ""):
                self.respond(403, b"Origin mismatch", "text/plain")
                return
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 4096:
                raise ValueError("invalid request length")
            request = json.loads(self.rfile.read(length))
            if route == "/api/motion":
                if not isinstance(request, dict) or set(request) != {"mode", "spin_rate_rps", "frame", "session"}:
                    raise ValueError("invalid motion request fields")
                mode = request["mode"]
                rate = request["spin_rate_rps"]
                if mode not in ("normal", "spin") or type(rate) not in (int, float) or not math.isfinite(rate) or abs(rate) > 30:
                    raise ValueError("invalid motion mode or rate")
                if mode == "spin" and rate == 0:
                    raise ValueError("spin mode requires nonzero rate")
                with self.server.goal_lock:
                    data = load_snapshot(self.snapshot)
                    state = data["state"]
                    if (data["stale"] or not data.get("accepts_goals") or state.get("status") != 1
                            or request["frame"] not in (1, 2) or type(request["frame"]) is not int
                            or request["frame"] != state.get("frame")
                            or request["session"] != state.get("session")):
                        self.respond(409, json.dumps({"error": "模式未切换：需要新鲜定位、匹配坐标系及自主模式。"}, ensure_ascii=False).encode(), "application/json")
                        return
                    request_id = max(time.time_ns(), self.server.last_goal_id + 1)
                    self.server.last_goal_id = request_id
                    issued = int(time.time() * 1000)
                    command = dict(version=1, request_id=str(request_id),
                                   session=request["session"], frame=request["frame"],
                                   issued_ms=issued, expires_ms=issued + 300000,
                                   mode=mode, spin_rate_rps=0.0 if mode == "normal" else float(rate))
                    target = Path(str(self.snapshot) + ".motion.json")
                    target.parent.mkdir(parents=True, exist_ok=True)
                    fd, name = tempfile.mkstemp(prefix=target.name + ".", dir=target.parent)
                    try:
                        with os.fdopen(fd, "w") as output:
                            json.dump(command, output, allow_nan=False)
                        os.replace(name, target)
                    finally:
                        if os.path.exists(name):
                            os.unlink(name)
                self.respond(202, json.dumps({"request_id": str(request_id), "mode": mode, "spin_rate_rps": command["spin_rate_rps"]}).encode(), "application/json")
                return
            if not isinstance(request, dict) or set(request) != {"action", "x", "y", "z", "yaw", "frame", "session"}:
                raise ValueError("invalid request fields")
            if request["action"] not in ("go", "cancel"):
                raise ValueError("invalid action")
            for key in ("x", "y", "z", "yaw"):
                value = request[key]
                if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > (100 if key == "yaw" else 1e5):
                    raise ValueError("invalid coordinate")
            with self.server.goal_lock:
                data = load_snapshot(self.snapshot)
                state = data["state"]
                if (data["stale"] or not data.get("accepts_goals") or state.get("status") != 1
                        or request["frame"] not in (1, 2) or type(request["frame"]) is not int
                        or request["frame"] != state.get("frame")
                        or request["session"] != state.get("session")):
                    self.respond(409, json.dumps({"error": "目标未发送：需要新鲜定位、匹配坐标系及启用 Web 目标的自主模式。"}, ensure_ascii=False).encode(), "application/json")
                    return
                task_id = max(time.time_ns(), self.server.last_goal_id + 1)
                self.server.last_goal_id = task_id
                issued = int(time.time() * 1000)
                command = dict(request, version=1, task_id=str(task_id),
                               issued_ms=issued, expires_ms=issued + 300000)
                target = Path(str(self.snapshot) + ".goal.json")
                target.parent.mkdir(parents=True, exist_ok=True)
                fd, name = tempfile.mkstemp(prefix=target.name + ".", dir=target.parent)
                try:
                    with os.fdopen(fd, "w") as output:
                        json.dump(command, output, allow_nan=False)
                    os.replace(name, target)
                finally:
                    if os.path.exists(name):
                        os.unlink(name)
            self.respond(202, json.dumps({"task_id": str(task_id), "status": "queued"}).encode(), "application/json")
        except (ValueError, TypeError, KeyError, RecursionError):
            self.respond(400, b'{"error":"Invalid goal request"}', "application/json")
        except OSError:
            self.respond(503, b'{"error":"Navigation mailbox unavailable"}', "application/json")

    def do_GET(self):
        route = urlsplit(self.path).path
        if route == "/api/parameters":
            try:
                if self.parameters is None:
                    self.parameter_response(503, {"error": "参数服务未启用"})
                    return
                query = parse_qs(urlsplit(self.path).query)
                data = (self.parameters.read(query["id"][0]) if "id" in query
                        else {"files": self.parameters.catalog()})
                self.parameter_response(200, data)
            except (ValueError, OSError, UnicodeError) as error:
                self.parameter_response(400, {"error": str(error)})
        elif route == "/api/prior-map":
            self.parameter_response(200, self.prior_map or {"unavailable": True})
        elif route == "/api/logs":
            self.parameter_response(200, load_recent_logs(self.snapshot))
        elif route == "/api/snapshot":
            try:
                data = load_snapshot(self.snapshot, self.workspace)
                status = 200
            except (OSError, ValueError, TypeError, RecursionError):
                data = {"error": "快照尚未就绪或格式无效，请检查对应进程与快照路径。"}
                status = 503
            self.respond(status, json.dumps(data, ensure_ascii=False,
                                           allow_nan=False).encode(),
                         "application/json; charset=utf-8")
        elif route in ASSETS:
            name, content_type = ASSETS[route]
            if self.workspace == "autoaim" and route in ("/", "/app.js"):
                name = "autoaim.html" if route == "/" else "autoaim.js"
            body = Path(__file__).with_name(name).read_bytes()
            if self.workspace == "autoaim" and route == "/parameters":
                body = body.replace("导航调试台".encode(), "自瞄调试台".encode())
            self.respond(200, body, content_type)
        else:
            self.respond(404, b"Not found", "text/plain")

    def log_message(self, fmt, *args):
        # 高频轮询不逐帧写日志，错误保留 HTTP 状态供客户端显示。
        if args and str(args[1]) not in ("200", "503"):
            super().log_message(fmt, *args)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot", type=Path, required=True)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--workspace", choices=("navigation", "autoaim"), default="navigation")
    parser.add_argument("--autoaim-snapshot", type=Path)
    parser.add_argument("--autoaim-port", type=int, default=8081)
    parser.add_argument("--prior-map", type=Path)
    args = parser.parse_args()
    prior_map = load_prior_map(args.prior_map) if args.prior_map else None
    if not 1 <= args.port <= 65535 or not 1 <= args.autoaim_port <= 65535:
        parser.error("port must be in [1,65535]")
    if args.autoaim_snapshot and args.port == args.autoaim_port:
        parser.error("navigation and autoaim require different ports")
    servers, threads = [], []
    parameter_lock = threading.Lock()
    stopped = threading.Event()
    def stop(*_):
        stopped.set()
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    specs = [(args.workspace, args.snapshot, args.port)]
    if args.autoaim_snapshot:
        specs.append(("autoaim", args.autoaim_snapshot, args.autoaim_port))
    try:
        # 先绑定全部端口；任一失败时释放已绑定端口。
        for workspace, snapshot, port in specs:
            parameters = ParameterStore(workspace=workspace)
            parameters.lock = parameter_lock  # 共用配置的校验和保存跨端口串行化。
            server = ThreadingHTTPServer((args.host, port), partial(
                Handler, snapshot=snapshot, workspace=workspace, parameters=parameters,
                prior_map=prior_map if workspace == "navigation" else None))
            server.daemon_threads = True
            servers.append(server)
            print(f"{workspace} debug listening on {args.host}:{server.server_port}", flush=True)
            for url in access_urls(args.host, server.server_port):
                print(f"  Open: {url}", flush=True)
        for server in servers:
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            threads.append(thread)
        while not stopped.wait(0.2):
            if any(not thread.is_alive() for thread in threads):
                raise RuntimeError("debug HTTP server exited")
    finally:
        for server in servers[:len(threads)]:
            server.shutdown()
        for server in servers:
            server.server_close()
        for thread in threads:
            thread.join()


if __name__ == "__main__":
    main()
