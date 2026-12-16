"""Run identical single-goal Gazebo navigation tasks sequentially. JSONL on stdout."""

import argparse
import json
import os
import re
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[3]
PLANNERS = (
    "grid_esdf_neupan",
    "grid_esdf_mppi",
    "grid_esdf_ego",
    "grid_esdf_minco",
    "grid_esdf_minco_opt",
    "astar",
    "astar_bspline",
    "jps",
    "jps_bspline",
)
TASKS = {
    "straight": ((-3.8, 3.5), 10),
    "diagonal": ((-3.8, 3.0), 10),
    "lateral": ((-4.8, 1.5), 18),
}


def run(planner, goal, duration, tmp):
    args = [
        "bin/pure_nav_sim_navigation",
        "--config",
        "config/simulation/gazebosim.yaml",
        "--controller",
        "mpc",
        "--planner",
        planner,
        "--fast",
        "--duration",
        str(duration),
        "--goal",
        *map(str, goal),
        "--snapshot",
        str(tmp / "frame.json"),
        "--trace",
    ]
    process = subprocess.run(
        args,
        cwd=ROOT,
        text=True,
        capture_output=True,
        timeout=120,
        env=dict(os.environ, GZ_PARTITION=f"pure_nav_benchmark_{os.getpid()}"),
    )
    if (
        process.returncode
        or "NeuPAN worker unavailable" in process.stderr
        or "NeuPAN send failed" in process.stderr
    ):
        raise RuntimeError(process.stderr[-2000:] + process.stdout[-500:])
    summary = json.loads(
        next(
            line
            for line in reversed(process.stdout.splitlines())
            if line.startswith('{"steps":')
        )
    )
    if summary["steps"] != duration * 1000:
        raise RuntimeError("incomplete simulation")
    metrics = (
        "first_arrival_s",
        "arrived",
        "goal_distance_m",
        "path_length_m",
        "local_calls",
        "local_ready",
        "local_p50_ms",
        "local_p95_ms",
        "valid_commands",
    )
    if planner in ("grid_esdf_neupan", "grid_esdf_mppi"):
        # The shared grid guard requires a full two-second prediction.
        leases = [
            int(ns)
            for ns in re.findall(
                r"local_rejected .*?min_prediction_ns=(-?\d+)", process.stderr
            )
        ]
        if len(leases) != summary["local_calls"] - summary["local_ready"]:
            raise RuntimeError("missing rejected-request diagnostics")
        summary["short_prediction_rejects"] = sum(
            0 <= ns < 2_000_000_000 for ns in leases
        )
        metrics += ("short_prediction_rejects",)
    return {
        **{k: summary[k] for k in metrics},
        "backoffs": process.stderr.count("recovery=backing_off"),
        "solver_errors": process.stderr.count("NeuPAN solve failed"),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=TASKS)
    parser.add_argument("--planner", choices=PLANNERS)
    args = parser.parse_args()
    with TemporaryDirectory() as directory:
        for name, (goal, duration) in TASKS.items():
            if args.task and args.task != name:
                continue
            for planner in PLANNERS:
                if args.planner and args.planner != planner:
                    continue
                print(name, planner, file=sys.stderr, flush=True)
                result = run(planner, goal, duration, Path(directory))
                print(
                    json.dumps(
                        dict(
                            task=name,
                            goal=goal,
                            duration_s=duration,
                            planner=planner,
                            **result,
                        )
                    ),
                    flush=True,
                )


if __name__ == "__main__":
    main()
