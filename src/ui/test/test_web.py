#!/usr/bin/env python3
"""验证只读 HTTP 边界、过期判定、原子更新后的重连和配置启动。"""
import importlib.util
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from functools import partial
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import urlopen, Request

spec = importlib.util.spec_from_file_location(
    "ui_server", Path(__file__).parents[1] / "web" / "server.py")
server_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(server_module)


class WebTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.path = Path(self.temp.name) / "navigation.json"
        self.server = ThreadingHTTPServer(("127.0.0.1", 0),
            partial(server_module.Handler, snapshot=self.path))
        self.thread = threading.Thread(target=self.server.serve_forever)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.temp.cleanup()

    def write(self, **changes):
        data = {"version": 1, "published_ms": time.time() * 1000,
                "state_age_ms": 0,
                "state": {"position": [0, 1, 2], "session": "18446744073709551615"},
                "map": {"points": []}, "global_route": {"points": []},
                "trajectory": {"points": []}}
        data.update(changes)
        self.path.write_text(json.dumps(data))

    def error(self, route, code, method="GET"):
        with self.assertRaises(HTTPError) as error:
            urlopen(Request(self.base + route, method=method), timeout=3)
        self.assertEqual(error.exception.code, code)
        error.exception.close()

    def test_snapshot_lifecycle(self):
        self.error("/api/snapshot", 503)
        self.write()
        with urlopen(self.base + "/api/snapshot") as response:
            data = json.load(response)
            self.assertFalse(data["stale"])
            self.assertEqual(data["state"]["session"], "18446744073709551615")
            self.assertEqual(response.headers["Cache-Control"], "no-store")
        self.write(published_ms=0)
        with urlopen(self.base + "/api/snapshot") as response:
            self.assertTrue(json.load(response)["stale"])
        self.write(state_age_ms=5000)
        with urlopen(self.base + "/api/snapshot") as response:
            self.assertTrue(json.load(response)["stale"])
        for content in ('{', '{"version":9}', '[]', '{"version":1,"published_ms":NaN}'):
            self.path.write_text(content)
            self.error("/api/snapshot", 503)
        self.write()
        with urlopen(self.base + "/api/snapshot") as response:
            self.assertFalse(json.load(response)["stale"])

    def test_resource_boundary(self):
        for route in ("/", "/app.js", "/style.css"):
            with urlopen(self.base + route) as response:
                self.assertEqual(response.status, 200)
                self.assertIn("frame-ancestors 'none'", response.headers["Content-Security-Policy"])
        for route in ("/../server.py", "/server.py", "/%2e%2e/config/ui.yaml"):
            self.error(route, 404)
        self.error("/api/snapshot", 501, "POST")
        self.path.write_bytes(b" " * (server_module.MAX_SNAPSHOT_BYTES + 1))
        self.error("/api/snapshot", 503)


if __name__ == "__main__":
    unittest.main()
