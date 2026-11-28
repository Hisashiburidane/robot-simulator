"""Small scan-to-grid mapper for stand-alone experiments."""

from dataclasses import replace
import json
from math import atan2, cos, floor, isfinite, sin
from pathlib import Path
from typing import Literal

from sim.engine import GRID_HEIGHT, GRID_RESOLUTION, GRID_WIDTH, GRID_X, GRID_Y, Simulator, header, transform, vector
from sim.navigation import wrap

LocalizationSource = Literal["scan_match", "ground_truth", "slam_toolbox", "amcl"]


def validate_grid(grid: dict) -> dict:
    """Validate the portable JSON form of a ROS OccupancyGrid message."""
    if not isinstance(grid, dict) or not isinstance(grid.get("header"), dict) or not isinstance(grid.get("info"), dict):
        raise ValueError("occupancy grid requires header, info and data fields")
    info = grid["info"]
    width, height, resolution = info.get("width"), info.get("height"), info.get("resolution")
    if type(width) is not int or type(height) is not int or not 1 <= width <= 4096 or not 1 <= height <= 4096:
        raise ValueError("occupancy grid dimensions must be integers from 1 to 4096")
    if type(resolution) not in (int, float) or not 0 < resolution <= 10:
        raise ValueError("occupancy grid resolution must be between 0 and 10 metres")
    data = grid.get("data")
    if not isinstance(data, list) or len(data) != width * height or any(
        type(value) is not int or not -1 <= value <= 100 for value in data
    ):
        raise ValueError("occupancy grid data must contain width*height integer values in [-1, 100]")
    if not isinstance(grid["header"].get("frame_id", ""), str):
        raise ValueError("occupancy grid frame_id must be a string")
    origin = info.get("origin")
    if not isinstance(origin, dict) or not isinstance(origin.get("position"), dict) or not isinstance(origin.get("orientation"), dict):
        raise ValueError("occupancy grid origin requires position and orientation objects")
    coordinates = [*origin["position"].values(), *origin["orientation"].values()]
    if any(type(value) not in (int, float) or not isfinite(value) for value in coordinates):
        raise ValueError("occupancy grid origin coordinates must be finite numbers")
    return grid


def import_grid(simulator, grid: dict) -> None:
    validate_grid(grid)
    info = grid["info"]
    expected_origin = (GRID_X, GRID_Y)
    origin = info.get("origin", {}).get("position", {})
    orientation = info.get("origin", {}).get("orientation", {})
    yaw = 2 * atan2(orientation.get("z", 0), orientation.get("w", 1))
    if (info["width"], info["height"]) != (GRID_WIDTH, GRID_HEIGHT) or abs(info["resolution"] - GRID_RESOLUTION) > 1e-9:
        raise ValueError("imported grid dimensions and resolution must match the simulator grid")
    if abs(origin.get("x", 0) - expected_origin[0]) > 1e-6 or abs(origin.get("y", 0) - expected_origin[1]) > 1e-6 or abs(yaw) > 1e-6:
        raise ValueError("imported grid origin must match the simulator odom grid origin")
    simulator.grid[:] = [None if value < 0 else max(-25, min(25, round((value - 50) / 2))) for value in grid["data"]]


def export_grid(simulator, stamp_ns: int = 0) -> dict:
    load_time = simulator.map_load_time or header(stamp_ns, "odom")["stamp"]
    return Simulator.make_grid(stamp_ns, "odom", simulator.grid, load_time)


class MappingSession:
    """Small map I/O facade; map documents use the ROS JSON message shape."""

    def __init__(self, simulator):
        self.simulator = simulator
        self.source: LocalizationSource = "scan_match"

    def select_source(self, source: LocalizationSource) -> None:
        if source not in ("scan_match", "ground_truth", "slam_toolbox", "amcl"):
            raise ValueError(f"unsupported localization source: {source}")
        self.source = source

    def load(self, source: Path) -> dict:
        try:
            grid = validate_grid(json.loads(source.read_text(encoding="utf-8")))
            import_grid(self.simulator, grid)
            return grid
        except (OSError, json.JSONDecodeError) as error:
            raise ValueError(f"cannot load occupancy grid {source}: {error}") from error

    def save(self, grid: dict, destination: Path) -> None:
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(json.dumps(validate_grid(grid), allow_nan=False, indent=2) + "\n", encoding="utf-8")


class ScanMapper:
    def __init__(self, sim, known_map=False):
        self.pose = replace(sim.odom)
        self.previous_odom = replace(sim.odom)
        self.grid = [None] * (GRID_WIDTH * GRID_HEIGHT)
        self.load_time = None
        self.frames = 0
        self.known_map = known_map
        if known_map:
            for index in range(len(self.grid)):
                x = GRID_X + (index % GRID_WIDTH + 0.5) * GRID_RESOLUTION
                y = GRID_Y + (index // GRID_WIDTH + 0.5) * GRID_RESOLUTION
                self.grid[index] = 25 if any(box.touches(x, y, 0.07) for box in sim.boxes) else -25

    def observe(self, odom, scan):
        estimate = self.pose
        old = self.previous_odom
        delta_x, delta_y = odom.x - old.x, odom.y - old.y
        moving = abs(delta_x) + abs(delta_y) + abs(wrap(odom.yaw - old.yaw)) > 0.0001
        shift = estimate.yaw - old.yaw
        estimate.x += delta_x * cos(shift) - delta_y * sin(shift)
        estimate.y += delta_x * sin(shift) + delta_y * cos(shift)
        estimate.yaw = wrap(estimate.yaw + wrap(odom.yaw - old.yaw))
        self.previous_odom = replace(odom)

        if self.frames >= 3 and self.frames % 2 == 1 and moving:
            hits = [
                (scan["angle_min"] + i * scan["angle_increment"], value)
                for i, value in enumerate(scan["ranges"])
                if i % 5 == 0 and value is not None and value < scan["range_max"] - 0.01
            ]
            if len(hits) >= 8:
                self.match(hits)
        if not self.known_map:
            Simulator.integrate_scan(self, scan, position=estimate)
        self.frames += 1

    def match(self, hits):
        pose = self.pose
        best = float("-inf")
        correction = 0.0, 0.0, 0.0
        for yaw in (0.0, -0.048, 0.048, -0.096, 0.096):
            offsets = [(distance * cos(angle + pose.yaw + yaw), distance * sin(angle + pose.yaw + yaw)) for angle, distance in hits]
            for dx in (0.0, -0.10, 0.10):
                for dy in (0.0, -0.10, 0.10):
                    score = -10 * (abs(dx) + abs(dy)) - 28 * abs(yaw)
                    for ex, ey in offsets:
                        x = floor((pose.x + dx + ex - GRID_X) / GRID_RESOLUTION)
                        y = floor((pose.y + dy + ey - GRID_Y) / GRID_RESOLUTION)
                        if 0 <= x < GRID_WIDTH and 0 <= y < GRID_HEIGHT:
                            score += (self.grid[y * GRID_WIDTH + x] or 0) / 12
                    if score > best:
                        best = score
                        correction = dx, dy, yaw
        dx, dy, yaw = correction
        pose.x += dx
        pose.y += dy
        pose.yaw = wrap(pose.yaw + yaw)

    trace = Simulator.trace

    def map(self, stamp):
        if self.load_time is None:
            self.load_time = header(stamp, "map")["stamp"]
        return Simulator.make_grid(stamp, "map", self.grid, self.load_time)

    def tf(self, stamp, odom):
        angle = wrap(self.pose.yaw - odom.yaw)
        x = self.pose.x - (odom.x * cos(angle) - odom.y * sin(angle))
        y = self.pose.y - (odom.x * sin(angle) + odom.y * cos(angle))
        return transform(stamp, "map", "odom", vector(x, y), angle)
