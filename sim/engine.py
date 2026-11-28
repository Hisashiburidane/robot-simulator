"""Planar physics, sensor models and ROS message construction."""

from dataclasses import asdict, dataclass
from math import atan2, cos, floor, hypot, isfinite, pi, sin
from random import Random

from sim.world import LIDAR, WORLD, obstacles

TICK = 0.02
WATCHDOG_TICKS = 25  # 500 ms at 50 Hz
BASE_COLLISION_RADIUS = 0.62
PRESETS = {
    "ideal": {"noise": 0.0, "dropout": 0.0, "drift": 0.0},
    "noisy": {"noise": 0.10, "dropout": 0.15, "drift": 0.12},
}
ANGLE_MIN = -pi
ANGLE_STEP = 2 * pi / LIDAR["count"]
GRID_WIDTH, GRID_HEIGHT = 144, 104
GRID_RESOLUTION = 0.1
GRID_X, GRID_Y = -7.2, -5.2
SENSOR_TRANSFORMS = (
    ("laser", (0.0, 0.0, LIDAR["height"]), (0.0, 0.0, 0.0, 1.0)),
    ("imu_link", (0.0, 0.0, 0.48), (0.0, 0.0, 0.0, 1.0)),
    ("ultrasonic_link", (0.33, 0.0, 0.29), (0.0, 0.0, 0.0, 1.0)),
    # ROS optical axes are x right, y down, z forward.
    ("camera_optical_frame", (0.32, 0.0, 0.49), (-0.5, 0.5, -0.5, 0.5)),
)


def clamp(value, low, high):
    return max(low, min(high, value))


def number(value, low, high):
    if type(value) not in (float, int) or value < low or value > high:
        return None
    return float(value) if isfinite(value) else None


def velocity_axis(value, limit):
    if type(value) not in (float, int) or isinstance(value, float) and not isfinite(value):
        return 0.0
    return float(clamp(value, -limit, limit))


def vector(x=0.0, y=0.0, z=0.0):
    return {"x": x, "y": y, "z": z}


def orientation(yaw=0.0):
    return {**vector(z=sin(yaw / 2)), "w": cos(yaw / 2)}


def header(stamp, frame):
    sec, nanosec = divmod(stamp, 1_000_000_000)
    return {"stamp": {"sec": sec, "nanosec": nanosec}, "frame_id": frame}


def transform(stamp, parent, child, translation, yaw=0.0):
    return {
        "header": header(stamp, parent), "child_frame_id": child,
        "transform": {"translation": translation, "rotation": orientation(yaw)},
    }


def covariance(*diagonal):
    size = len(diagonal)
    return [diagonal[row] if row == col else 0.0 for row in range(size) for col in range(size)]


@dataclass
class Planar:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def pose(self):
        return {"position": vector(self.x, self.y), "orientation": orientation(self.yaw)}

    def twist(self):
        return {"linear": vector(self.x, self.y), "angular": vector(z=self.yaw)}


class Simulator:
    def __init__(self):
        self.layout = "warehouse"
        self.settings = PRESETS["ideal"].copy()
        self.seed = 51
        self.start_pose = Planar(**WORLD["start"])
        self.run = 0
        self.reset()

    def reset(self):
        self.run += 1
        self.ticks = 0
        self.truth = Planar(**asdict(self.start_pose))
        self.odom = Planar(**asdict(self.start_pose))
        self.velocity = Planar()
        self.odom_velocity = Planar()
        self.acceleration = vector(z=9.81)
        self.collision = False
        self.boxes = obstacles(self.layout)
        self.random = Random(self.seed)
        self.grid = [None] * (GRID_WIDTH * GRID_HEIGHT)
        self.map_load_time = None
        self.stop()

    def configure(self, args):
        layout = args.get("layout", self.layout)
        if not isinstance(layout, str) or layout not in WORLD["layouts"]:
            raise ValueError("unknown layout")
        preset = args.get("preset")
        if preset is not None and (not isinstance(preset, str) or preset not in PRESETS):
            raise ValueError("unknown sensor preset")
        settings = (self.settings if preset is None else PRESETS[preset]).copy()
        for key, maximum in {"noise": 0.25, "dropout": 0.5, "drift": 0.25}.items():
            if key in args:
                value = number(args[key], 0, maximum)
                if value is None:
                    raise ValueError(f"{key} must be between 0 and {maximum}")
                settings[key] = value
        self.settings = settings
        if layout != self.layout:
            self.layout = layout
            self.reset()

    def apply_scenario(self, document):
        from sim.scenario import validate

        scenario = validate(document)
        self.layout = scenario["layout"]
        self.seed = scenario["seed"]
        self.start_pose = Planar(**scenario["initial_pose"])
        self.settings = scenario["sensor"].copy()
        self.reset()
        return scenario

    def drive(self, msg, owner):
        linear = msg.get("linear", {})
        angular = msg.get("angular", {})
        if not isinstance(linear, dict) or not isinstance(angular, dict):
            raise ValueError("Twist linear and angular fields must be objects")
        command = Planar(
            velocity_axis(linear.get("x"), 0.95),
            velocity_axis(linear.get("y"), 0.65),
            velocity_axis(angular.get("z"), 1.75),
        )
        self.command = command
        self.owner = owner if command != Planar() else None
        self.deadline = self.ticks + WATCHDOG_TICKS
        return command.twist()

    def stop(self, owner=None):
        if owner is None or owner == self.owner:
            self.command = Planar()
            self.owner = None
            self.deadline = 0

    def advance(self):
        if self.ticks >= self.deadline:
            self.stop()
        self.ticks += 1
        truth, command = self.truth, self.command
        x, y, yaw = truth.x, truth.y, truth.yaw
        c, s = cos(yaw), sin(yaw)
        target_x = x + (command.x * c - command.y * s) * TICK
        target_y = y + (command.x * s + command.y * c) * TICK
        if not any(box.touches(target_x, y, BASE_COLLISION_RADIUS) for box in self.boxes):
            truth.x = target_x
        if not any(box.touches(truth.x, target_y, BASE_COLLISION_RADIUS) for box in self.boxes):
            truth.y = target_y
        self.collision = truth.x != target_x or truth.y != target_y
        truth.yaw = atan2(sin(yaw + command.yaw * TICK), cos(yaw + command.yaw * TICK))

        prev = self.velocity
        dx = (truth.x - x) / TICK
        dy = (truth.y - y) / TICK
        self.velocity = Planar(dx * c + dy * s, -dx * s + dy * c, command.yaw)
        self.acceleration = vector((self.velocity.x - prev.x) / TICK, (self.velocity.y - prev.y) / TICK, 9.81)
        drift = self.settings["drift"]
        self.odom_velocity = Planar(
            self.velocity.x * (1 + drift), self.velocity.y * (1 + drift),
            self.velocity.yaw * (1 - drift * 0.5) + hypot(dx, dy) * drift * 0.43,
        )
        odom, speed = self.odom, self.odom_velocity
        c, s = cos(odom.yaw), sin(odom.yaw)
        odom.x += (speed.x * c - speed.y * s) * TICK
        odom.y += (speed.x * s + speed.y * c) * TICK
        odom.yaw = atan2(sin(odom.yaw + speed.yaw * TICK), cos(odom.yaw + speed.yaw * TICK))

    def scan(self, stamp):
        truth = self.truth
        noise, dropout = self.settings["noise"], self.settings["dropout"]
        ranges = []
        for index in range(LIDAR["count"]):
            angle = truth.yaw + ANGLE_MIN + index * ANGLE_STEP
            if dropout and self.random.random() < dropout:
                ranges.append(None)
                continue
            dx, dy = cos(angle), sin(angle)
            distance = min(box.distance(truth.x, truth.y, dx, dy) for box in self.boxes)
            if distance >= LIDAR["max"]:
                ranges.append(LIDAR["max"])
            else:
                error = self.random.gauss(0, noise) if noise else 0
                ranges.append(round(clamp(distance + error, LIDAR["min"], LIDAR["max"]), 3))
        return {
            "header": header(stamp, "laser"),
            "angle_min": ANGLE_MIN, "angle_max": ANGLE_MIN + (len(ranges) - 1) * ANGLE_STEP,
            "angle_increment": ANGLE_STEP, "time_increment": 0.0, "scan_time": LIDAR["period"],
            "range_min": LIDAR["min"], "range_max": LIDAR["max"],
            "ranges": ranges, "intensities": [],
        }

    def integrate_scan(self, scan, position=None):
        odom = self.odom if position is None else position
        x = floor((odom.x - GRID_X) / GRID_RESOLUTION)
        y = floor((odom.y - GRID_Y) / GRID_RESOLUTION)
        for index, distance in enumerate(scan["ranges"]):
            if distance is None:
                continue
            angle = odom.yaw + ANGLE_MIN + index * ANGLE_STEP
            end_x = floor((odom.x + distance * cos(angle) - GRID_X) / GRID_RESOLUTION)
            end_y = floor((odom.y + distance * sin(angle) - GRID_Y) / GRID_RESOLUTION)
            self.trace(x, y, end_x, end_y, distance < LIDAR["max"])

    def trace(self, x, y, end_x, end_y, hit):
        dx, dy = abs(end_x - x), -abs(end_y - y)
        step_x = 1 if x < end_x else -1
        step_y = 1 if y < end_y else -1
        error = dx + dy
        while True:
            end = x == end_x and y == end_y
            if 0 <= x < GRID_WIDTH and 0 <= y < GRID_HEIGHT:
                cell = y * GRID_WIDTH + x
                self.grid[cell] = clamp((self.grid[cell] or 0) + (12 if end and hit else -3), -25, 25)
            if end:
                return
            twice = error * 2
            if twice >= dy:
                error += dy
                x += step_x
            if twice <= dx:
                error += dx
                y += step_y

    def grid_message(self, stamp):
        if self.map_load_time is None:
            self.map_load_time = header(stamp, "odom")["stamp"]
        return self.make_grid(stamp, "odom", self.grid, self.map_load_time)

    @staticmethod
    def make_grid(stamp, frame, grid, load_time):
        return {
            "header": header(stamp, frame),
            "info": {
                "map_load_time": load_time,
                "resolution": GRID_RESOLUTION, "width": GRID_WIDTH, "height": GRID_HEIGHT,
                "origin": Planar(GRID_X, GRID_Y).pose(),
            },
            "data": [-1 if cell is None else 50 + cell * 2 for cell in grid],
        }

    def state(self):
        return {
            "protocol": 1, "run": self.run, "layout": self.layout, "settings": self.settings.copy(),
            "truth": asdict(self.truth), "odom": asdict(self.odom), "velocity": asdict(self.velocity),
            "seed": self.seed, "initial_pose": asdict(self.start_pose),
            "collision": self.collision, "active": self.owner is not None,
            "error": hypot(self.truth.x - self.odom.x, self.truth.y - self.odom.y),
        }

    def static_transforms(self, stamp):
        transforms = []
        for child, (x, y, z), (qx, qy, qz, qw) in SENSOR_TRANSFORMS:
            item = transform(stamp, "base_link", child, vector(x, y, z))
            item["transform"]["rotation"] = {"x": qx, "y": qy, "z": qz, "w": qw}
            transforms.append(item)
        return {"transforms": transforms}

    def samples(self, stamp):
        spread = self.settings["drift"] ** 2 + 0.001
        odom_covariance = covariance(spread, spread, 100.0, 100.0, 100.0, spread)
        scan = self.scan(stamp)
        self.integrate_scan(scan)
        # TF precedes the scan so consumers can resolve its acquisition timestamp immediately.
        messages = {
            "/tf": {"transforms": [
                transform(stamp, "odom", "base_link", vector(self.odom.x, self.odom.y), self.odom.yaw)
            ]},
            "/odom": {
                "header": header(stamp, "odom"), "child_frame_id": "base_link",
                "pose": {"pose": self.odom.pose(), "covariance": odom_covariance},
                "twist": {"twist": self.odom_velocity.twist(), "covariance": odom_covariance},
            },
            "/imu/data": {
                "header": header(stamp, "imu_link"), "orientation": orientation(self.truth.yaw),
                "orientation_covariance": covariance(0.001, 0.001, 0.001),
                "angular_velocity": vector(z=self.velocity.yaw),
                "angular_velocity_covariance": covariance(0.001, 0.001, 0.001),
                "linear_acceleration": self.acceleration, "linear_acceleration_covariance": covariance(0.01, 0.01, 0.01),
            },
            "/scan": scan,
            "/sim/state": self.state(),
        }
        if self.ticks % 20 == 5:
            messages["/sim/map"] = self.grid_message(stamp)
        return messages
