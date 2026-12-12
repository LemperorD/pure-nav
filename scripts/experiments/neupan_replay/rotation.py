"""隔离评估官方 DUNE 权重的几何误差与固定航向假设。"""

import json
from pathlib import Path

import numpy as np

from replay import make_planner, predict, prepare


def clearance(points, size):
    """点到轴对齐矩形的欧氏距离，内部取零。"""
    return np.linalg.norm(np.maximum(np.abs(points) - np.asarray(size) / 2, 0), axis=-1)


def body_points(points, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return points @ np.array([[c, -s], [s, c]])


def distance_test(size):
    planner = make_planner(size)
    import torch

    dune = planner.pan.dune_layer
    # 均匀取 360 个方位，每个方位从矩形边界外 1 至 50 cm 沿径向采样。
    angle = np.deg2rad(np.arange(360))
    rays = np.column_stack((np.cos(angle), np.sin(angle)))
    boundary = 1 / np.max(np.abs(rays) / (np.asarray(size) / 2), axis=1)
    radius = boundary[:, None] + np.arange(1, 51) / 100
    points = (radius[:, :, None] * rays[:, None, :]).reshape(-1, 2)
    exact = clearance(points, size)
    with torch.no_grad():
        tensor = torch.tensor(points, dtype=dune.G.dtype)
        estimate = dune.cal_objective_distance(dune.model(tensor).T, tensor.T).numpy()
    if not np.isfinite(estimate).all():
        raise ValueError("DUNE 返回非有限距离")
    error = estimate - exact
    return dict(
        size_m=size,
        samples=len(points),
        mae_m=float(np.abs(error).mean()),
        max_abs_m=float(np.abs(error).max()),
        negative=int((estimate < 0).sum()),
    )


def rotation_test(size):
    # 在障碍点环绕的固定位置原地转动，单独考察朝向变化，不引入平移误差。
    angles = np.deg2rad(np.arange(360))
    radii = np.arange(1, int(np.ceil(np.linalg.norm(size) * 50)) + 1) / 100
    points = (
        np.column_stack((np.cos(angles), np.sin(angles)))[:, None, :]
        * radii[None, :, None]
    ).reshape(-1, 2)
    points = points[clearance(points, size) > 1e-8]
    fixed = clearance(points, size)
    swept = fixed.copy()
    for yaw in np.linspace(0, np.pi, 181):
        swept = np.minimum(swept, clearance(body_points(points, yaw), size))
    return dict(
        size_m=size,
        outside_initial=len(points),
        swept_contacts=int((swept < 1e-8).sum()),
        max_clearance_loss_m=float((fixed - swept).max()),
    )


def held_step(local, yaw, rate, period):
    """对一周期内恒定的车体系速度和角速度做解析积分。"""
    half = rate * period / 2
    return body_points(local, -yaw - half) * period * np.sinc(half / np.pi)


def translation_test():
    snapshot = json.loads(Path(__file__).with_name("example.json").read_text())
    pose, path, obstacles = prepare(snapshot, 0.1, 1)
    result = predict(pose, path, obstacles)
    if result["result"] != "prediction":
        raise ValueError(result)
    # 理想全向底盘仿真，航向由独立的匀速旋转模型给出。
    velocity = np.array(result["v_xy_mps"])
    dt = result["dt_s"]
    xy = np.array(result["xy"])
    trials = []
    straight = xy[0] + np.cumsum(velocity * dt, axis=0)
    for rate in [0.0, 1.0, -1.0, 2 * np.pi]:
        pos = xy[0].copy()
        yaw = pose[2, 0]
        trace = [pos.copy()]
        for v in velocity:
            for _ in range(10):
                local = body_points(v, yaw)
                pos += held_step(local, yaw, rate, dt / 10)
                yaw += rate * dt / 10
            trace.append(pos.copy())
        trials.append(
            dict(
                yaw_rate_rad_s=rate,
                end_xy_m=pos.tolist(),
                max_spin_delta_m=float(
                    np.linalg.norm(trace[1:] - straight, axis=1).max()
                ),
                max_plan_error_m=float(np.linalg.norm(trace - xy, axis=1).max()),
            )
        )
    return trials


if __name__ == "__main__":
    sizes = [(1.6, 2.0), (0.5, 0.4)]
    print(
        json.dumps(
            dict(
                dune=[distance_test(size) for size in sizes],
                rotation=[rotation_test(size) for size in sizes],
                translation=translation_test(),
            ),
            indent=2,
            allow_nan=False,
        )
    )
