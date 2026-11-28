"""Deterministic fixtures and a CPU camera that runs with the browser closed."""

from base64 import b64encode
from dataclasses import asdict, dataclass
from math import atan2, cos, hypot, sin, tan
import struct
import zlib

from sim.engine import header
from sim.world import WORLD

WIDTH, HEIGHT = 208, 132
CX, CY = WIDTH / 2, HEIGHT / 2
FOCAL = 133.0
COLORS = WORLD["training"]["colors"]
START_FIXTURES = (
    ("red_block", "block", "red", 0.45, -0.62, 0.30),
    ("green_block", "block", "green", 1.08, 0.82, 0.32),
    ("blue_block", "block", "blue", 0.8, -2.39, 0.32),
    ("ball", "ball", "red", 2.75, -1.0, 0.32),
    ("tag_0", "tag", "gray", 1.9, 0.18, 0.56),
    ("steps", "stairs", "yellow", 3.9, 0.6, 0.78),
)
LINE = WORLD["training"]["line"]
TAG = WORLD["training"]["tag"]


def lab_color(rgb):
    def linear(channel):
        channel /= 255
        return channel / 12.92 if channel < 0.04045 else ((channel + 0.055) / 1.055) ** 2.4

    def curve(channel):
        return channel ** (1 / 3) if channel > 0.008856 else 7.787 * channel + 16 / 116

    r, g, b = map(linear, rgb)
    x = curve((0.4124564 * r + 0.3575761 * g + 0.1804375 * b) / 0.95047)
    y = curve(0.2126729 * r + 0.7151522 * g + 0.0721750 * b)
    z = curve((0.0193339 * r + 0.1191920 * g + 0.9503041 * b) / 1.08883)
    return [round(max(0, min(255, component))) for component in (
        (116 * y - 16) * 2.55, 128 + 500 * (x - y), 128 + 200 * (y - z)
    )]


LAB_COLORS = {name: lab_color(rgb) for name, rgb in COLORS.items()}


@dataclass
class Fixture:
    id: str
    kind: str
    color: str
    x: float
    y: float
    size: float
    z: float = 0.0

    def detection(self, robot, boxes):
        dx, dy = self.x - robot.x, self.y - robot.y
        bearing = atan2(dy, dx) - robot.yaw
        depth = dx * cos(robot.yaw) + dy * sin(robot.yaw)
        if depth <= 0.08 or abs(FOCAL * tan(bearing)) > CX + 40:
            return None
        distance = hypot(dx, dy)
        if any(box.distance(robot.x, robot.y, dx / distance, dy / distance) < distance - 0.15 for box in boxes):
            return None
        u = round(CX - FOCAL * tan(bearing))
        sample = {
            **asdict(self), "distance": distance, "bearing": atan2(sin(bearing), cos(bearing)),
            "u": u, "depth": depth, "lab": LAB_COLORS[self.color],
        }
        if self.kind == "tag":
            sample.update({"family": "tag36h11", "tag_id": 0, "translation": {"x": depth, "y": distance * sin(bearing), "z": self.z}})
        if self.kind in ("person", "face"):
            extent = FOCAL * self.size / depth
            base = CY - 16 + FOCAL * (0.49 - self.z) / depth - extent
            points = {"nose": (0, 0.15)}
            if self.kind == "person":
                points.update({"left_shoulder": (-0.18, 0.36), "right_shoulder": (0.18, 0.36),
                               "left_wrist": (-0.28, 0.56), "right_wrist": (0.28, 0.56),
                               "left_ankle": (-0.1, 0.94), "right_ankle": (0.1, 0.94)})
            sample["keypoints"] = {name: [round(u + x * extent), round(base + (y - 1) * extent)]
                                   for name, (x, y) in points.items()}
        return sample


def fixtures(layout):
    return {item[0]: Fixture(*item) for item in START_FIXTURES} if layout == "training" else {}


def floor_distance(x, y, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0, min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy)))
    return hypot(x - (a[0] + dx * t), y - (a[1] + dy * t))


def line_bearing(robot):
    x = robot.x + 0.4 * cos(robot.yaw)
    y = robot.y + 0.4 * sin(robot.yaw)
    index = min(range(len(LINE) - 1), key=lambda i: floor_distance(x, y, LINE[i], LINE[i + 1]))
    a, b = LINE[index], LINE[index + 1]
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0, min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy) + 0.08))
    if floor_distance(x, y, a, b) > 0.8:
        return None
    tx, ty = a[0] + dx * t, a[1] + dy * t
    angle = atan2(ty - robot.y, tx - robot.x) - robot.yaw
    return atan2(sin(angle), cos(angle))


def png(rows):
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    data = b"".join(b"\x00" + row for row in rows)
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", WIDTH, HEIGHT, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(data, level=2))
        + chunk(b"IEND", b"")
    )


class Camera:
    def __init__(self, sim):
        self.sim = sim

    def frames(self, stamp, objects, pose, wanted):
        msg_header = header(stamp, "camera_optical_frame")
        result = {}
        if "/camera_info" in wanted:
            result["/camera_info"] = {
                "header": msg_header, "height": HEIGHT, "width": WIDTH, "distortion_model": "plumb_bob",
                "d": [0.0] * 5, "k": [FOCAL, 0.0, CX, 0.0, FOCAL, CY, 0.0, 0.0, 1.0],
                "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                "p": [FOCAL, 0.0, CX, 0.0, 0.0, FOCAL, CY, 0.0, 0.0, 0.0, 1.0, 0.0],
                "binning_x": 0, "binning_y": 0,
                "roi": {"x_offset": 0, "y_offset": 0, "height": 0, "width": 0, "do_rectify": False},
            }
        camera_topics = {"/image_raw", "/image_raw/compressed", "/usb_cam/image_raw", "/sim/vision/mask"}
        if camera_topics & wanted:
            rows, masks = self.render(objects, pose, "/sim/vision/mask" in wanted)
            if "/image_raw/compressed" in wanted:
                result["/image_raw/compressed"] = {
                    "header": msg_header, "format": "rgb8; png compressed rgb8", "data": b64encode(png(rows)).decode("ascii"),
                }
            for topic in {"/image_raw", "/usb_cam/image_raw"} & wanted:
                result[topic] = {
                    "header": msg_header, "height": HEIGHT, "width": WIDTH, "encoding": "rgb8",
                    "is_bigendian": 0, "step": WIDTH * 3, "data": b64encode(b"".join(rows)).decode("ascii"),
                }
            if masks is not None:
                result["/sim/vision/mask"] = {
                    "header": msg_header, "height": HEIGHT, "width": WIDTH, "encoding": "mono8",
                    "is_bigendian": 0, "step": WIDTH, "data": b64encode(b"".join(masks)).decode("ascii"),
                }
        return result

    def render(self, objects, pose, make_mask=False):
        robot = self.sim.truth
        c, s = cos(robot.yaw), sin(robot.yaw)
        camera_z = 0.49 + (pose["height"] + 10) * 0.014
        horizon = CY - 16 + FOCAL * pose["pitch"] * 0.8
        training = self.sim.layout == "training"
        x0, y0 = robot.x + 0.32 * c, robot.y + 0.32 * s
        columns = []
        for col in range(WIDTH):
            side = (CX - col) / FOCAL
            dx, dy = c - s * side, s + c * side
            distance = min((box.distance(x0, y0, dx, dy) for box in self.sim.boxes), default=10)
            d = min(18, max(0.06, distance))
            columns.append((dx, dy, distance, horizon - FOCAL * (1.05 - camera_z) / d, horizon + FOCAL * camera_z / d))

        rows = []
        masks = [bytearray(WIDTH) for _ in range(HEIGHT)] if make_mask else None
        for row in range(HEIGHT):
            pixels = bytearray()
            floor_depth = FOCAL * camera_z / max(1, row - horizon)
            for dx, dy, distance, top, bottom in columns:
                if top <= row <= bottom:
                    shade = round(35 + 89 / (1 + distance * 0.18))
                    color = (shade - 11, shade, shade + 7)
                elif row >= horizon:
                    x, y = x0 + floor_depth * dx, y0 + floor_depth * dy
                    line = training and floor_depth < 7 and any(floor_distance(x, y, a, b) < 0.07 for a, b in zip(LINE, LINE[1:]))
                    tile = (int(x * 2) + int(y * 2)) % 2
                    color = (21, 23, 24) if line else (114 + 5 * tile, 121 + 5 * tile, 125 + 5 * tile)
                else:
                    color = (42, 55, 68)
                pixels.extend(color)
            rows.append(pixels)

        detections = [item.detection(robot, self.sim.boxes) for item in objects.values()]
        visible = sorted((item for item in detections if item), key=lambda item: -item["depth"])
        for item in visible:
            length = max(0.10, item["depth"] - 0.32)
            u = round(CX - (CX - item["u"]) * item["depth"] / length)
            size = max(2, round(FOCAL * item["size"] / length))
            base = round(horizon + FOCAL * (camera_z - item["z"]) / length)
            if item["kind"] == "tag":
                base -= size // 3
            elif item["kind"] in ("face", "person"):
                base -= size
            color = COLORS[item["color"]]
            for row in range(max(0, base - size), min(base, HEIGHT)):
                for col in range(max(0, u - size // 2), min(u - size // 2 + size, WIDTH)):
                    if item["kind"] == "tag":
                        shade = TAG[min(9, (row - base + size) * 10 // size)][min(9, (col - u + size // 2) * 10 // size)]
                        pixel = (shade, shade, shade)
                    elif item["kind"] in ("ball", "face"):
                        if hypot(row - base + size / 2, col - u) > size / 2:
                            continue
                        eyes = item["kind"] == "face" and abs(row - base + size * 0.62) < size * 0.053 and abs(abs(col - u) - size * 0.19) < size * 0.062
                        pixel = (17, 22, 31) if eyes else color
                    elif item["kind"] == "person":
                        vertical = (row - base + size) / size
                        lateral = (col - u) / size
                        head = hypot((vertical - 0.14) * 1.3, lateral) < 0.14
                        torso = 0.33 < vertical < 0.65 and abs(lateral) < 0.21
                        legs = vertical >= 0.65 and abs(abs(lateral) - 0.10) < 0.074
                        arms = 0.31 < vertical < 0.57 and abs(abs(lateral) - 0.22 - (vertical - 0.31) * 0.3) < 0.064
                        if not (head or torso or legs or arms):
                            continue
                        pixel = (219, 178, 139) if head else color
                    elif item["kind"] == "stairs":
                        step = (col - u + size // 2) * 3 // size
                        if row < base - (step + 1) * size // 3:
                            continue
                        pixel = tuple(max(0, channel - 20 * step) for channel in color)
                    else:
                        pixel = color
                    rows[row][col * 3:col * 3 + 3] = pixel
                    if masks is not None:
                        masks[row][col] = 255 if item["kind"] in ("person", "face") else 0
        return rows, masks


def ultrasonic(robot, boxes):
    x, y = robot.x + 0.33 * cos(robot.yaw), robot.y + 0.33 * sin(robot.yaw)
    return min(
        (box.distance(x, y, cos(robot.yaw + skew), sin(robot.yaw + skew))
         for box in boxes for skew in (-0.19, -0.095, 0.0, 0.095, 0.19)),
        default=4.0,
    )
