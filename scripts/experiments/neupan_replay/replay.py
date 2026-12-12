"""离线读取 pure-nav v1 调试快照，输出 NeuPAN 的二维预测轨迹。"""

import argparse
import contextlib
import json
import math
import os
from pathlib import Path
import sys

import numpy as np


def matrix(values, columns):
    data = np.asarray(values, dtype=float)
    if (
        data.ndim != 2
        or data.shape[1] != columns
        or not len(data)
        or not np.isfinite(data).all()
    ):
        raise ValueError(f"需要非空、有限的 N×{columns} 数组")
    return data


def prepare(snapshot, z_min, z_max):
    state, route = snapshot["state"], snapshot["global_route"]
    if snapshot["version"] != 1 or state["status"] != 1 or state["tracked_frame"] != 3:
        raise ValueError("仅支持 v1 快照且需要有效车体定位")
    if route["status"] != 1 or route["recovering"]:
        raise ValueError("需要正常规划的就绪全局路径")
    volume = snapshot["occupancy"]
    if (
        state["frame"] not in (1, 2)
        or not state["frame"] == route["frame"] == volume["frame"]
    ):
        raise ValueError("定位、路径、占据点必须使用同一 map 或 odom 坐标系")

    px, py, pz = matrix([state["position"]], 3)[0]
    q = matrix([state["orientation"]], 4)[0]
    if not np.isclose(np.linalg.norm(q), 1, atol=1e-3):
        raise ValueError("姿态四元数未归一化")
    x, y, z, w = q / np.linalg.norm(q)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pose = np.array([[px], [py], [yaw]])

    # 从最近的线段投影处截取剩余路径，避免冷启动时回到全局起点。
    xy = matrix(route["points"], 3)[:, :2]
    xy = xy[np.r_[True, np.linalg.norm(np.diff(xy, axis=0), axis=1) > 1e-6]]
    if len(xy) < 2:
        raise ValueError("全局路径没有有效线段")
    delta = np.diff(xy, axis=0)
    t = (([px, py] - xy[:-1]) * delta).sum(1) / (delta ** 2).sum(1)
    proj = xy[:-1] + np.clip(t, 0, 1)[:, None] * delta
    i = np.argmin(np.linalg.norm(proj - [px, py], axis=1))
    path = np.vstack((proj[i], xy[i + 1 :]))
    path = path[np.r_[np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-6, True]]

    if not math.isfinite(z_min) or not math.isfinite(z_max) or z_min >= z_max:
        raise ValueError("高度区间无效")
    points = matrix(volume["points"], 3)
    dz = points[:, 2] - pz
    obstacles = np.unique(points[(dz >= z_min) & (dz <= z_max), :2], axis=0)
    if not len(obstacles):
        raise ValueError("高度区间内缺少占据点，无法验证避障")
    return pose, path, obstacles.T


def make_planner(size=None):
    os.environ["TORCH_FORCE_WEIGHTS_ONLY_LOAD"] = "1"
    import neupan as upstream
    import yaml

    root = Path(upstream.__file__).resolve().parents[1]
    config = root / "example/convex_obs/omni/planner.yaml"
    params = yaml.safe_load(config.read_text())
    pan = params["pan"]
    pan["dune_checkpoint"] = str((root / pan["dune_checkpoint"]).resolve(strict=True))
    robot = params["robot"]
    if size is not None:
        robot.update(length=size[0], width=size[1])
    return upstream.neupan.init_from_yaml(
        str(config), pan=pan, robot=robot, time_print=False
    )


def velocities(polar):
    """官方 omni 优化变量是平移速率和参考系内运动方向角。"""
    speed, angle = matrix(polar, 2).T
    return np.column_stack((speed * np.cos(angle), speed * np.sin(angle)))


def predict(pose, path, obstacles):
    planner = make_planner()
    import torch

    if np.linalg.norm(path[-1] - pose[:2, 0]) <= planner.ipath.arrive_threshold:
        return {"result": "arrived", "xy": [], "v_xy_mps": []}

    # 官方接口需要等间距的 [x, y, 切向角, 前进挡] 列向量。
    path = np.vstack((pose[:2, 0], path))
    path = path[np.r_[True, np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-6]]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    count = math.ceil(s[-1] / (planner.dt * planner.ref_speed))
    samples = np.linspace(0, s[-1], count + 1)
    xy = np.column_stack([np.interp(samples, s, axis) for axis in path.T])
    dx, dy = np.diff(xy, axis=0).T
    heading = np.unwrap(np.arctan2(dy, dx))
    reference = np.column_stack((xy, np.r_[heading, heading[-1]], np.ones(len(xy))))
    planner.set_initial_path([row[:, None] for row in reference])
    with torch.no_grad():
        action, info = planner(pose, obstacles)
    if info["stop"] or info["collision"] or info["arrive"]:
        return {
            "result": "arrived" if info["arrive"] else "stop",
            "xy": [],
            "v_xy_mps": [],
        }
    states = matrix(np.hstack(info["opt_state_list"]).T, 3)
    velocity = velocities(info["vel_tensor"].detach().cpu().numpy().T)
    if len(velocity) != planner.T or not np.allclose(
        velocity[0], action.ravel(), atol=1e-5
    ):
        raise ValueError("速度序列与首步动作不一致")
    if len(states) != planner.T + 1:
        raise ValueError("预测轨迹长度异常")
    return {
        "result": "prediction",
        "dt_s": planner.dt,
        "xy": states[:, :2].tolist(),
        "v_xy_mps": velocity.tolist(),
    }


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("snapshot", type=Path)
    cli.add_argument("--z-min", type=float, default=0.1)
    cli.add_argument("--z-max", type=float, default=1.0)
    args = cli.parse_args()
    try:
        inputs = prepare(json.loads(args.snapshot.read_text()), args.z_min, args.z_max)
        with contextlib.redirect_stdout(sys.stderr):
            result = predict(*inputs)
        print(json.dumps(result, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError, ImportError) as exc:
        cli.error(str(exc))
