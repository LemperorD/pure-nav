"""使用官方 CPU 模型，比较相同路径上近、远两组占据点的预测。"""

import json
from pathlib import Path

import numpy as np

from replay import predict, prepare


def main():
    data = json.loads(Path(__file__).with_name("example.json").read_text())
    pose, path, points = prepare(data, 0.1, 1)
    near = predict(pose, path, points)
    far = predict(pose, path, points + np.array([[0], [10]]))
    for result in (near, far):
        if result["result"] != "prediction":
            raise RuntimeError(result)
        assert np.shape(result["v_xy_mps"]) == (len(result["xy"]) - 1, 2)
        np.testing.assert_allclose(result["xy"][0], pose[:2, 0], atol=1e-3)
    deviation = np.linalg.norm(np.subtract(near["xy"], far["xy"]), axis=1).max()
    if deviation < 1e-3:
        raise RuntimeError("移动障碍后未检测到轨迹变化")
    print(f"预测点数 {len(near['xy'])}，两条轨迹最大偏差 {deviation:.4f} m")


if __name__ == "__main__":
    main()
