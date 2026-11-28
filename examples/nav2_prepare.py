"""Export a scene's occupancy grid for Nav2 and optionally load the same scene online."""

import argparse
import json
from pathlib import Path
from time import monotonic

from websockets.sync.client import connect

from sim.engine import Simulator
from sim.mapping import ScanMapper
from sim.runtime import SimulationRuntime


def export_map(scenario, directory):
    simulator = Simulator()
    scenario = simulator.apply_scenario(scenario)
    runtime = SimulationRuntime(simulator)
    runtime.puppy.load_scenario_fixtures(scenario["fixtures"])
    grid = ScanMapper(simulator, known_map=True).map(0)
    info = grid["info"]
    width, height = info["width"], info["height"]
    origin = info["origin"]["position"]
    colors = {0: 254, 100: 0, -1: 205}
    pixels = bytes(colors[value] for row in range(height - 1, -1, -1)
                   for value in grid["data"][row * width:(row + 1) * width])
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "map.pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode("ascii") + pixels)
    metadata = (
        "image: map.pgm\nmode: trinary\nnegate: 0\n"
        f"resolution: {info['resolution']}\norigin: [{origin['x']}, {origin['y']}, 0.0]\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.25\n"
    )
    (directory / "map.yaml").write_text(metadata, encoding="utf-8")
    return scenario


def call_service(socket, service, args):
    socket.send(json.dumps({"op": "call_service", "id": service, "service": service, "args": args}))
    deadline = monotonic() + 5
    while True:
        reply = json.loads(socket.recv(timeout=max(0, deadline - monotonic())))
        if reply.get("op") == "service_response" and reply.get("id") == service:
            if not reply.get("result"):
                raise RuntimeError(f"{service} failed: {reply.get('values')}")
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--bridge-url", help="Simulator whose current scene will be replaced")
    args = parser.parse_args()
    scenario = export_map(json.loads(args.scenario.read_text(encoding="utf-8")), args.output)
    if args.bridge_url:
        with connect(args.bridge_url, open_timeout=3) as socket:
            call_service(socket, "/sim/scenario", {"action": "load", "scenario": scenario})
            call_service(socket, "/sim/mapping_source", {"source": "amcl"})
            call_service(socket, "/sim/resume", {})
    print(args.output / "map.yaml")


if __name__ == "__main__":
    main()
