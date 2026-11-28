from dataclasses import dataclass
import json
from math import inf
from pathlib import Path

WORLD = json.loads(Path(__file__).with_name("world.json").read_text(encoding="utf-8"))
LIDAR = WORLD["lidar"]


@dataclass(frozen=True)
class Box:
    x: float
    y: float
    w: float
    h: float

    def distance(self, x, y, dx, dy):
        near, far = -inf, inf
        for offset, direction, half_width in (
            (x - self.x, dx, self.w / 2),
            (y - self.y, dy, self.h / 2),
        ):
            if abs(direction) < 1e-10:
                if abs(offset) > half_width:
                    return inf
                continue
            first = (-half_width - offset) / direction
            second = (half_width - offset) / direction
            near = max(near, min(first, second))
            far = min(far, max(first, second))
        return max(near, 0) if far >= max(near, 0) else inf

    def touches(self, x, y, radius):
        dx = max(0, abs(x - self.x) - self.w / 2)
        dy = max(0, abs(y - self.y) - self.h / 2)
        return dx * dx + dy * dy < radius * radius


def obstacles(layout):
    return [
        Box(item["x"], item["y"], item["w"], item["h"])
        for item in [*WORLD["walls"], *WORLD["layouts"][layout]]
    ]
