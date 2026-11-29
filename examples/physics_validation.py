"""Measure the rigid-body model's gait and terrain in a fixed-step experiment."""

import argparse
from importlib.metadata import version
import json
from math import atan2, cos, hypot, sin, sqrt
from pathlib import Path
import platform

from sim.engine import Planar
from sim.robot_model import FourLegRuntime, JOINT_NAMES, PyBulletBackend


def measure_gait(command, *, previous_command=None):
    with FourLegRuntime() as runtime:
        if previous_command is not None:
            runtime.command(previous_command)
        for _ in range(100):
            start = runtime.advance()["ground_truth"]

        runtime.command(command)
        ticks = 500
        last_yaw = start["rpy"][2]
        yaw_change = 0.0
        peak_displacement = 0.0
        contact_ticks = tracking_error_sq = peak_tilt = 0
        for _ in range(ticks):
            step = runtime.advance()
            truth = step["ground_truth"]
            yaw = truth["rpy"][2]
            yaw_change += atan2(sin(yaw - last_yaw), cos(yaw - last_yaw))
            last_yaw = yaw
            peak_displacement = max(peak_displacement, hypot(
                truth["position"][0] - start["position"][0], truth["position"][1] - start["position"][1]
            ))
            contact_ticks += any(truth["foot_contacts"].values())
            peak_tilt = max(peak_tilt, hypot(*truth["rpy"][:2]))
            tracking_error_sq += sum(
                (step["joint_feedback_rad"][joint] - step["joint_targets_rad"][joint]) ** 2
                for joint in JOINT_NAMES
            )

        seconds = ticks * runtime.backend.time_step
        dx, dy, _ = (p - q for p, q in zip(truth["position"], start["position"]))
        heading = start["rpy"][2]
        forward = dx * cos(heading) + dy * sin(heading)
        lateral = -dx * sin(heading) + dy * cos(heading)
        return {
            "duration_s": seconds,
            "requested_forward_m_s": command.x,
            "requested_yaw_rad_s": command.yaw,
            "measured_forward_m_s": forward / seconds,
            "measured_lateral_m_s": lateral / seconds,
            "measured_yaw_rad_s": yaw_change / seconds,
            "max_displacement_m": peak_displacement,
            "joint_tracking_rmse_rad": sqrt(tracking_error_sq / (ticks * len(JOINT_NAMES))),
            "foot_contact_fraction": contact_ticks / ticks,
            "max_base_tilt_rad": peak_tilt,
        }


def gait_failures(measurements):
    """Flat-floor simulation regression limits, evaluated independently of hardware."""
    failures = []

    def check(name, metric, lower, upper):
        value = measurements[name][metric]
        if not lower <= value <= upper:
            failures.append(f"{name}.{metric} = {value:.4g}, expected [{lower}, {upper}]")

    for name in measurements:
        check(name, "max_base_tilt_rad", 0, 0.35)
        check(name, "foot_contact_fraction", 0.90, 1.0)

    check("idle", "max_displacement_m", 0, 0.005)
    check("stop", "max_displacement_m", 0, 0.05)
    for name in ("forward", "reverse"):
        target = measurements[name]["requested_forward_m_s"]
        check(name, "measured_forward_m_s", target - 0.08, target + 0.08)
        check(name, "measured_lateral_m_s", -0.03, 0.03)
        check(name, "measured_yaw_rad_s", -0.05, 0.05)

    for name in ("turn", "turn_right"):
        target = measurements[name]["requested_yaw_rad_s"]
        check(name, "measured_yaw_rad_s", target - 0.30, target + 0.30)
        check(name, "max_displacement_m", 0, 0.60)
    return failures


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
            "reverse": measure_gait(Planar(x=-0.2)),
            "turn": measure_gait(Planar(yaw=0.5)),
            "turn_right": measure_gait(Planar(yaw=-0.5)),
            "stop": measure_gait(Planar(), previous_command=Planar(x=0.2)),
        },
    }
    report["failures"] = gait_failures(report["gait"])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    summary = json.dumps(report, indent=2, allow_nan=False)
    args.output.write_text(summary + "\n", encoding="utf-8")
    print(summary)
    if report["failures"]:
        raise SystemExit("\n".join(report["failures"]))


if __name__ == "__main__":
    main()
