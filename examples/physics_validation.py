"""Measure the rigid-body model's gait and terrain in a fixed-step experiment."""

import argparse
from importlib.metadata import version
import json
from math import atan2, cos, hypot, sin, sqrt
from pathlib import Path
import platform

from sim.engine import Planar
from sim.robot_model import FourLegRuntime, JOINT_NAMES, PyBulletBackend


def measure_gait(command):
    with FourLegRuntime() as runtime:
        for _ in range(100):
            start = runtime.advance()["ground_truth"]

        runtime.command(command)
        ticks = 150
        contact_ticks = tracking_error_sq = peak_tilt = 0
        for _ in range(ticks):
            step = runtime.advance()
            truth = step["ground_truth"]
            contact_ticks += any(truth["foot_contacts"].values())
            peak_tilt = max(peak_tilt, hypot(*truth["rpy"][:2]))
            tracking_error_sq += sum(
                (step["joint_feedback_rad"][joint] - step["joint_targets_rad"][joint]) ** 2
                for joint in JOINT_NAMES
            )

        seconds = ticks * runtime.backend.time_step
        dx, dy, _ = (p - q for p, q in zip(truth["position"], start["position"]))
        heading = start["rpy"][2]
        yaw_change = truth["rpy"][2] - heading
        forward = dx * cos(heading) + dy * sin(heading)
        lateral = -dx * sin(heading) + dy * cos(heading)
        return {
            "duration_s": seconds,
            "requested_forward_m_s": command.x,
            "requested_yaw_rad_s": command.yaw,
            "measured_forward_m_s": forward / seconds,
            "measured_lateral_m_s": lateral / seconds,
            "measured_yaw_rad_s": atan2(sin(yaw_change), cos(yaw_change)) / seconds,
            "joint_tracking_rmse_rad": sqrt(tracking_error_sq / (ticks * len(JOINT_NAMES))),
            "foot_contact_fraction": contact_ticks / ticks,
            "max_base_tilt_rad": peak_tilt,
        }


def heights(terrain, xs):
    with PyBulletBackend(terrain=terrain) as physics:
        hits = physics.raycast([(x, 0, 3) for x in xs], [(x, 0, -1) for x in xs])
    if not all(hit["hit"] for hit in hits):
        raise RuntimeError(f"some vertical rays missed the {terrain} surface")
    return [hit["point"][2] for hit in hits]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("runs/physics-validation/metrics.json"))
    args = parser.parse_args()
    stairs = heights("stairs", [1.3, 1.74, 2.18, 2.62])
    slope = heights("slope", [0.9, 3.5])
    if any(abs(height - expected) > 0.002 for height, expected in zip(stairs, (0.06, 0.12, 0.18, 0.24))):
        raise RuntimeError(f"unexpected stair heights {stairs}")
    if abs(slope[0] - slope[1]) < 0.25:
        raise RuntimeError(f"unexpected slope heights {slope}")

    report = {
        "architecture": platform.machine(),
        "pybullet": version("pybullet"),
        "stairs_heights_m": stairs,
        "slope_heights_m": slope,
        "gait": {
            "idle": measure_gait(Planar()),
            "forward": measure_gait(Planar(x=0.2)),
            "turn": measure_gait(Planar(yaw=0.5)),
        },
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    summary = json.dumps(report, indent=2, allow_nan=False)
    args.output.write_text(summary + "\n", encoding="utf-8")
    print(summary)


if __name__ == "__main__":
    main()
