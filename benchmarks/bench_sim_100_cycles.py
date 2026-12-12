"""
100-cycle headless PyBullet pick-and-place benchmark.

Runs `ArmSim` for N scripted pick-and-place cycles (default 100), checks
per-cycle tracking error, final positioning error, settling time, peak grip
force, and table/ground collisions, and writes a reproducible JSON + text log.
"""

import argparse
import json
import os
import sys
import time
from datetime import datetime, timezone

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM_DIR = os.path.join(REPO_ROOT, "sim")
LOG_DIR = os.path.join(REPO_ROOT, "logs")
sys.path.insert(0, SIM_DIR)

from arm_sim import ArmSim, GRIPPER_DOWN, scripted_pick_place  # noqa: E402


def run_benchmark(cycles: int = 100, duration: float = 9.6):
    os.makedirs(LOG_DIR, exist_ok=True)
    # Write temporary URDF inside sim/ or cwd without polluting benchmarks/
    orig_cwd = os.getcwd()
    os.chdir(SIM_DIR)
    try:
        sim = ArmSim(gui=False)
        steps = int(duration / sim.dt)
        per_cycle = []
        t_start = time.perf_counter()

        for c in range(1, cycles + 1):
            sim.reset()
            home = sim.ee_pose()[0].tolist()
            for i in range(steps):
                t = i * sim.dt
                target, grip = scripted_pick_place(t, home)
                q = sim.solve_ik(target, GRIPPER_DOWN)
                sim.command_joints(q, grip)
                sim.step(target)

            rep = sim.report()
            rep["cycle"] = c
            rep["ground_collisions"] = sim.collisions()
            per_cycle.append(rep)

            if c % 10 == 0 or c == 1:
                print(
                    f"[{c:3d}/{cycles}] mean={rep['mean_tracking_error_mm']:.2f} mm, "
                    f"max={rep['max_tracking_error_mm']:.2f} mm, "
                    f"final={rep['final_error_mm']:.2f} mm, "
                    f"settle={rep['settling_time_s']} s, "
                    f"grip={rep['peak_grip_force_N']:.2f} N",
                    flush=True,
                )

        elapsed_s = time.perf_counter() - t_start
    finally:
        os.chdir(orig_cwd)

    means = [r["mean_tracking_error_mm"] for r in per_cycle]
    maxes = [r["max_tracking_error_mm"] for r in per_cycle]
    finals = [r["final_error_mm"] for r in per_cycle]
    settles = [r["settling_time_s"] for r in per_cycle if r["settling_time_s"] is not None]
    grips = [r["peak_grip_force_N"] for r in per_cycle]
    collisions = sum(r["ground_collisions"] for r in per_cycle)

    summary = {
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "cycles": cycles,
        "cycle_duration_s": duration,
        "wall_time_s": round(elapsed_s, 2),
        "overall_mean_tracking_error_mm": round(float(np.mean(means)), 4),
        "std_mean_tracking_error_mm": round(float(np.std(means)), 4),
        "min_cycle_mean_mm": round(float(np.min(means)), 4),
        "max_cycle_mean_mm": round(float(np.max(means)), 4),
        "worst_instant_error_mm": round(float(np.max(maxes)), 4),
        "mean_final_error_mm": round(float(np.mean(finals)), 4),
        "mean_settling_time_s": round(float(np.mean(settles)), 4) if settles else None,
        "mean_peak_grip_force_N": round(float(np.mean(grips)), 4),
        "total_ground_collisions": int(collisions),
    }

    payload = {"summary": summary, "cycles": per_cycle}
    json_path = os.path.join(LOG_DIR, "pybullet_100_cycles.json")
    log_path = os.path.join(LOG_DIR, "pybullet_100_cycles.log")

    with open(json_path, "w") as f:
        json.dump(payload, f, indent=2)

    lines = [
        "PyBullet 5-DOF Pick-and-Place Benchmark Log",
        f"Timestamp (UTC): {summary['timestamp_utc']}",
        f"Cycles completed: {summary['cycles']} (wall time: {summary['wall_time_s']} s)",
        f"Overall mean tracking error: {summary['overall_mean_tracking_error_mm']} mm "
        f"(std {summary['std_mean_tracking_error_mm']} mm)",
        f"Cycle mean range: [{summary['min_cycle_mean_mm']}, {summary['max_cycle_mean_mm']}] mm",
        f"Worst single-step error: {summary['worst_instant_error_mm']} mm",
        f"Mean final positioning error: {summary['mean_final_error_mm']} mm",
        f"Mean settling time (5 mm band): {summary['mean_settling_time_s']} s",
        f"Mean peak grip force: {summary['mean_peak_grip_force_N']} N",
        f"Total ground collisions: {summary['total_ground_collisions']}",
    ]
    with open(log_path, "w") as f:
        f.write("\n".join(lines) + "\n")

    print("\n" + "\n".join(lines))
    return payload


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--cycles", type=int, default=100)
    ap.add_argument("--duration", type=float, default=9.6)
    args = ap.parse_args()
    run_benchmark(cycles=args.cycles, duration=args.duration)
