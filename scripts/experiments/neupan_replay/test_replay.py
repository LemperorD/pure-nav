import json
from pathlib import Path
import unittest

import numpy as np

from replay import prepare, velocities
from rotation import held_step, clearance, body_points


class SnapshotTest(unittest.TestCase):
    def setUp(self):
        self.data = json.loads(Path(__file__).with_name("example.json").read_text())

    def test_omni_velocity(self):
        np.testing.assert_allclose(
            velocities([[2, np.pi / 2], [-1, 0]]), [[0, 2], [-1, 0]], atol=1e-12
        )
        with self.assertRaises(ValueError):
            velocities([[1, np.nan]])

    def test_held_step(self):
        v = np.array([1.0, 0.0])
        np.testing.assert_allclose(held_step(v, 0, 0, 1), v)
        np.testing.assert_allclose(held_step(v, 0, 1, np.pi / 2), [1, 1])
        np.testing.assert_allclose(held_step(v, 0, -1, np.pi / 2), [1, -1])

    def test_turning_rectangle(self):
        size = (0.5, 0.4)
        point = np.array([0.0, 0.23])
        self.assertAlmostEqual(clearance(point, size), 0.03)
        self.assertAlmostEqual(clearance(body_points(point, np.pi / 2), size), 0)

    def test_projection(self):
        self.data["state"].update(position=[4, 1, 2], orientation=[0, 0, 1, 0])
        self.data["occupancy"]["points"] += [[5, 2, 2.4], [5, 2, 2.5]]
        pose, path, obstacles = prepare(self.data, 0.1, 1)
        np.testing.assert_allclose(pose[:, 0], [4, 1, np.pi])
        np.testing.assert_allclose(path, [[4, 0], [5, 0], [10, 1]])
        np.testing.assert_allclose(obstacles, [[5], [2]])

    def test_invalid_snapshot(self):
        for section, key, value in [
            ("state", "status", 3),
            ("state", "orientation", [0] * 4),
            ("occupancy", "frame", 2),
            ("occupancy", "points", []),
            ("global_route", "recovering", True),
            ("global_route", "points", [[1, 1, 1]] * 2),
            ("global_route", "points", [[0, 0, 0], [None, 1, 2]]),
        ]:
            with self.subTest(section=section, key=key):
                data = {**self.data, section: {**self.data[section], key: value}}
                with self.assertRaises(ValueError):
                    prepare(data, 0.1, 1)


if __name__ == "__main__":
    unittest.main()
