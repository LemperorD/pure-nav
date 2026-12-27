#!/usr/bin/env python3
"""验证只读 HTTP 边界、过期判定、原子更新后的重连和配置启动。"""
import importlib.util
import json
import gzip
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


class PriorMapTest(unittest.TestCase):
    def test_pgm_coordinates_and_whitespace_pixel(self):
        from prior_map import load_prior_map
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)
            (path/'map.yaml').write_text('image: map.pgm\nresolution: 0.1\norigin: [2, 3, 1.57]\n')
            (path/'map.pgm').write_bytes(b'P5\n# comment\n2 1\n255\n\x0a\xff')
            result=load_prior_map(path/'map.yaml')
            self.assertEqual(result['origin'],[2,3,1.57])
            self.assertEqual(result['width'],2)
            self.assertTrue(result['data_url'].startswith('data:image/png;base64,'))
            (path/'map.pgm').write_bytes(b'P5\n2 1\n255\n\x0a')
            with self.assertRaises(ValueError): load_prior_map(path/'map.yaml')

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

    def test_gpu_asset_and_compressed_snapshot(self):
        with urlopen(self.base + "/scene.js") as response:
            self.assertIn(b"class MapScene", response.read())
        self.write(map={"points": [[1, 2, 3]] * 2000})
        request = Request(self.base + "/api/snapshot", headers={"Accept-Encoding": "gzip"})
        with urlopen(request) as response:
            self.assertEqual(response.headers["Content-Encoding"], "gzip")
            raw = response.read()
            decoded = gzip.decompress(raw)
            self.assertLess(len(raw), len(decoded))
            self.assertEqual(len(json.loads(decoded)["map"]["points"]), 2000)

    def test_workbench_navigation(self):
        for route in ('/', '/parameters'):
            with urlopen(self.base + route) as response:
                page = response.read().decode()
            self.assertIn('导航调试台', page)
            self.assertIn('class="workbench-tabs"', page)
            self.assertIn('href="/">可视化' if route == '/parameters' else 'href="/parameters">参数修改', page)
            self.assertIn(f'href="{route}" aria-current="page"', page)
        with urlopen(self.base + '/workbench.css') as response:
            self.assertEqual(response.headers.get_content_type(), 'text/css')
        with urlopen(self.base + '/api/logs') as response:
            payload = json.load(response)
            self.assertIn('records', payload)
            self.assertIsInstance(payload['records'], list)

    def post_goal(self, goal, headers=None):
        return urlopen(Request(self.base + "/api/goal", data=json.dumps(goal).encode(),
                               headers=headers or {"Content-Type": "application/json", "X-Pure-Nav": "1"}), timeout=3)

    def test_goal_mailbox(self):
        state = {"position": [0, 1, 2], "status": 1, "session": "7", "frame": 1}
        self.write(state=state, accepts_goals=True)
        goal = dict(action="go", x=1., y=2., z=0., yaw=.3, session="7", frame=1)
        with self.post_goal(goal) as response:
            self.assertEqual(response.status, 202)
            first = json.load(response)["task_id"]
        command = json.loads(Path(str(self.path) + ".goal.json").read_text())
        self.assertEqual(command["task_id"], first)
        self.assertEqual(command["session"], "7")
        self.assertEqual(command["action"], "go")
        with self.post_goal(dict(goal, action="cancel")) as response:
            self.assertGreater(int(json.load(response)["task_id"]), int(first))
        for changed, code in ((dict(goal, session="8"), 409), (dict(goal, x=float("nan")), 400),
                              (dict(goal, frame=True), 409), (dict(goal, unexpected=1), 400)):
            with self.assertRaises(HTTPError) as error:
                self.post_goal(changed)
            self.assertEqual(error.exception.code, code)
            error.exception.close()
        for headers in ({"Content-Type": "application/json"},
                        {"Content-Type": "application/json", "X-Pure-Nav": "1", "Origin": "http://evil.example"}):
            with self.assertRaises(HTTPError) as error:
                self.post_goal(goal, headers)
            self.assertEqual(error.exception.code, 403)
            error.exception.close()
        self.write(state=state, accepts_goals=False)
        with self.assertRaises(HTTPError) as error:
            self.post_goal(goal)
        self.assertEqual(error.exception.code, 409)
        error.exception.close()
        self.write(state=state, accepts_goals=True, state_age_ms=5000)
        with self.assertRaises(HTTPError) as error:
            self.post_goal(goal)
        self.assertEqual(error.exception.code, 409)
        error.exception.close()

    def test_resource_boundary(self):
        for route in ("/", "/app.js", "/style.css"):
            with urlopen(self.base + route) as response:
                self.assertEqual(response.status, 200)
                self.assertIn("frame-ancestors 'none'", response.headers["Content-Security-Policy"])
        for route in ("/../server.py", "/server.py", "/%2e%2e/config/ui.yaml"):
            self.error(route, 404)
        self.error("/api/snapshot", 404, "POST")
        self.path.write_bytes(b" " * (server_module.MAX_SNAPSHOT_BYTES + 1))
        self.error("/api/snapshot", 503)


if __name__ == "__main__":
    unittest.main()
