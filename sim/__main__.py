"""Run the simulation server or check the simulator by stepping it locally."""

import argparse
import asyncio
from contextlib import suppress
import json
import os
from pathlib import Path

from sim.action_groups import load_action_groups
from sim.engine import Simulator
from sim.runtime import SAMPLE_TICKS, STEP_NS, SimulationRuntime
from sim.server import run


def step_report(steps: int) -> dict:
    simulator = Simulator()
    runtime = SimulationRuntime(simulator)
    topics = set()
    for _ in range(steps):
        runtime.advance()
        if simulator.ticks % SAMPLE_TICKS == 0:
            stamp_ns = simulator.ticks * STEP_NS
            topics.update(runtime.sample(stamp_ns, set(), external_map=False))
    return {
        "steps": simulator.ticks,
        "sim_time_ns": runtime.sim_time_ns,
        "sampled_topics": sorted(topics),
        "state": {
            **simulator.state(), "sim_time_ns": runtime.sim_time_ns,
            "paused": runtime.paused, "rate": runtime.rate,
        },
    }


def positive_steps(raw: str) -> int:
    steps = int(raw)
    if steps < 1:
        raise argparse.ArgumentTypeError("steps must be at least 1")
    return steps


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--port", type=int, default=9090, help="start the WebSocket server (default: 9090)")
    mode.add_argument("--steps", type=positive_steps, help="run a fixed number of steps and print a JSON report")
    parser.add_argument("--host", default=os.environ.get("PUPPYPI_HOST", "127.0.0.1"), help="WebSocket bind address")
    parser.add_argument("--action-groups", type=Path, default=os.environ.get("PUPPYPI_ACTION_GROUP_DIR"),
                        help="directory of local PuppyPi PWM databases and .feet.json actions")
    args = parser.parse_args()
    if args.steps is not None:
        print(json.dumps(step_report(args.steps), ensure_ascii=False))
        return

    try:
        file_actions = load_action_groups(args.action_groups) if args.action_groups else None
    except (OSError, ValueError) as error:
        parser.exit(1, f"Cannot load action groups: {error}\n")
    try:
        with suppress(KeyboardInterrupt):
            asyncio.run(run(args.port, args.host, file_actions=file_actions))
    except ModuleNotFoundError as error:
        if error.name != "websockets":
            raise
        parser.exit(1, "Start the simulator in its uv environment: uv run python -m sim\n")
    except OSError as error:
        parser.exit(1, f"Cannot bind simulator to {args.host}:{args.port}: {error}\n")


if __name__ == "__main__":
    main()
