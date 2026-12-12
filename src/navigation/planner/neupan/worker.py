"""CPU NeuPAN worker. One local SOCK_SEQPACKET request per planning snapshot."""

import os
from pathlib import Path
import sys

os.environ["TORCH_FORCE_WEIGHTS_ONLY_LOAD"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
os.environ["OPENBLAS_NUM_THREADS"] = "1"

import numpy as np
import torch
import yaml
import neupan


def load():
    root = Path(neupan.__file__).resolve().parents[1]
    config = root / "example/convex_obs/omni/planner.yaml"
    params = yaml.safe_load(config.read_text())
    pan = params["pan"]
    pan["dune_checkpoint"] = str((root / pan["dune_checkpoint"]).resolve(strict=True))
    model = neupan.neupan.init_from_yaml(str(config), pan=pan, time_print=False)
    if model.T != 10 or model.dt != 0.1 or model.robot.kinematics != "omni":
        raise ValueError("unexpected NeuPAN configuration")
    return model


@torch.no_grad()
def solve(model, request):
    length, width, speed, yaw, count = request[:5]
    guide = request[5 : 5 + 2 * int(count)].reshape(-1, 2)
    obstacles = request[5 + 2 * int(count) :].reshape(-1, 2)
    # Uniform scaling keeps the pretrained rectangle unchanged and contains
    # the complete physical footprint. The C++ volume guard checks clearance.
    scale = min(np.ptp(model.robot.vertices, axis=1) / [length, width])
    guide = guide * scale
    guide = guide[np.r_[True, np.linalg.norm(np.diff(guide, axis=0), axis=1) > 1e-6]]
    if len(guide) < 2:
        return b"stop"
    ref = min(speed * scale, model.robot.max_speed[0, 0])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(guide, axis=0), axis=1))]
    n = min(2048, max(1, int(np.ceil(s[-1] / (ref * model.dt)))))
    samples = np.linspace(0, s[-1], n + 1)
    xy = np.column_stack([np.interp(samples, s, a) for a in guide.T])
    dx, dy = np.diff(xy, axis=0).T
    heading = np.unwrap(np.arctan2(dy, dx))
    path = np.column_stack((xy, np.r_[heading, heading[-1]], np.ones(len(xy))))
    model.reset()
    model.pan.current_nom_values = [None] * 4
    model.pan.dune_layer.min_distance = float("inf")
    model.set_reference_speed(ref)
    model.ipath.arrive_threshold = 1e-6
    model.set_initial_path([row[:, None] for row in path])
    # Seed the nonlinear velocity direction from the guide, not the chassis yaw.
    model.cur_vel_array[0, :] = ref
    model.cur_vel_array[1, :] = heading[0]
    action, info = model(
        np.array([[0.0], [0.0], [yaw]]), obstacles.T * scale if len(obstacles) else None
    )
    if info["stop"] or info["collision"] or info["arrive"]:
        return b"stop"
    positions = np.hstack(info["opt_state_list"])[:2].T / scale
    speed_opt, angle = info["vel_tensor"].cpu().numpy()
    velocity = (
        np.column_stack((np.cos(angle), np.sin(angle))) * (speed_opt / scale)[:, None]
    )
    # The omni action is already world-frame (vx, vy). Keep the solver's
    # first action through the same scale and time correction as its horizon.
    velocity[0] = action[:, 0] / scale
    # Retime the optimized samples uniformly when the solver exceeds cruise speed.
    factor = max(
        1.0,
        np.linalg.norm(velocity, axis=1).max() / speed,
        np.linalg.norm(np.diff(positions, axis=0), axis=1).max() / (speed * model.dt),
    )
    t = np.arange(model.T + 1) / factor
    xy = np.column_stack([np.interp(t, np.arange(model.T + 1), a) for a in positions.T])
    rates = np.vstack((velocity, [0.0, 0.0]))
    v = (
        np.column_stack([np.interp(t, np.arange(model.T + 1), a) for a in rates.T])
        / factor
    )
    return " ".join(map(str, np.column_stack((xy, v)).ravel())).encode()


def main():
    with os.fdopen(0, "r+b", buffering=0) as link:
        model = load()
        warmup = solve(model, np.array([0.5, 0.4, 0.5, 0, 2, 0, 0, 1, 0, 2, 1]))
        if warmup == b"stop":
            raise RuntimeError("NeuPAN warm-up failed")
        link.write(b"ready")
        while packet := link.read(131072):
            try:
                response = solve(model, np.fromstring(packet, sep=" "))
            except Exception as exc:
                print("NeuPAN solve failed:", exc, file=sys.stderr)
                response = b"stop"
            link.write(response)


if __name__ == "__main__":
    main()
