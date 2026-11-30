"""Load and preview PWM action databases and simulator foot coordinate files."""

import argparse
from bisect import bisect_right
from contextlib import closing
from dataclasses import dataclass
import json
from pathlib import Path
import re
import sqlite3

from sim.engine import number
from sim.kinematics import solve_leg_xz

PWM_SUFFIXES = (".d6a", ".d6ac")
COORDINATE_SUFFIX = ".feet.json"
SUFFIXES = (*PWM_SUFFIXES, COORDINATE_SUFFIX)
FEET_FORMAT = "puppypi-lab-feet-v1"
LEG_ORDER = ("front_left", "front_right", "rear_left", "rear_right")
MAX_FRAMES = 500
MAX_DURATION_MS = 120_000
MAX_FILES = 64
MAX_FILE_BYTES = 2 * 1024 * 1024


def action_name(value: str) -> str:
    for suffix in SUFFIXES:
        if value.endswith(suffix):
            return value.removesuffix(suffix)
    return value


def simulator_joints(pulses: tuple[int, ...]) -> tuple[float, ...]:
    # File channels are FR, FL, RR, RL. The simulator publishes FL, FR, RL, RR.
    # The offset, scale and mirrored signs are a simulator preview calibration.
    positions = []
    for offset, sign in ((2, 1), (0, -1), (6, 1), (4, -1)):
        hip = sign * (pulses[offset] - 1500) * 0.0009
        knee = sign * (pulses[offset + 1] - 1500) * 0.0012
        positions.extend((hip, knee))
    return tuple(positions)


@dataclass(frozen=True)
class ServoAction:
    frame_ends_ms: tuple[int, ...]
    targets: tuple[tuple[float, ...], ...]

    def duration_seconds(self) -> float:
        return self.frame_ends_ms[-1] / 1000

    def position_at(self, elapsed_ms: int, initial: tuple[float, ...]) -> tuple[float, ...]:
        frame = bisect_right(self.frame_ends_ms, elapsed_ms)
        if frame == len(self.targets):
            return self.targets[-1]
        start_ms = self.frame_ends_ms[frame - 1] if frame else 0
        start = self.targets[frame - 1] if frame else initial
        fraction = (elapsed_ms - start_ms) / (self.frame_ends_ms[frame] - start_ms)
        return tuple(a + fraction * (b - a) for a, b in zip(start, self.targets[frame]))


def open_action_database(path: Path) -> sqlite3.Connection:
    if path.stat().st_size > MAX_FILE_BYTES:
        raise ValueError("action database exceeds 2 MiB")
    connection = sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)
    try:
        connection.execute("PRAGMA trusted_schema=OFF")
    except sqlite3.Error:
        connection.close()
        raise
    return connection


def read_action_group(path: Path) -> ServoAction:
    try:
        with closing(open_action_database(path)) as database:
            table = database.execute(
                "SELECT sql FROM sqlite_master WHERE name = 'ActionGroup' COLLATE NOCASE AND type = 'table'"
            ).fetchone()
            if not table or not table[0].lstrip().upper().startswith("CREATE TABLE"):
                raise ValueError("expected an ActionGroup table")
            columns = {row[1].casefold() for row in database.execute('PRAGMA table_info("ActionGroup")')}
            expected = {"index", "time", *(f"servo{i}" for i in range(1, 9))}
            if columns != expected:
                raise ValueError("expected Index, Time and Servo1 through Servo8")
            rows = database.execute(
                'SELECT "Index", "Time", "Servo1", "Servo2", "Servo3", "Servo4", '
                '"Servo5", "Servo6", "Servo7", "Servo8" FROM "ActionGroup" ORDER BY "Index" LIMIT ?',
                (MAX_FRAMES + 1,),
            ).fetchall()
    except sqlite3.Error as error:
        raise ValueError("could not read SQLite action database") from error
    if not 1 <= len(rows) <= MAX_FRAMES:
        raise ValueError(f"action group must contain 1 to {MAX_FRAMES} frames")

    ends = []
    targets = []
    elapsed = 0
    previous_index = -1
    for index, duration, *pulses in rows:
        if type(index) is not int or index <= previous_index:
            raise ValueError("frame indices must be unique non-negative integers")
        previous_index = index
        if type(duration) is not int or not 1 <= duration <= 10_000:
            raise ValueError(f"frame {index} duration must be an integer from 1 to 10000 ms")
        if any(type(pulse) is not int or not 500 <= pulse <= 2500 for pulse in pulses):
            raise ValueError(f"frame {index} must contain eight integer PWM values from 500 to 2500")
        elapsed += duration
        ends.append(elapsed)
        targets.append(simulator_joints(tuple(pulses)))
    if elapsed > MAX_DURATION_MS:
        raise ValueError("action group duration exceeds 120 seconds")
    return ServoAction(tuple(ends), tuple(targets))


def coordinate_action(document: object) -> ServoAction:
    """Compile hip-relative x/z targets in centimetres into joint angle offsets."""
    if not isinstance(document, dict) or document.get("format") != FEET_FORMAT:
        raise ValueError(f"expected format {FEET_FORMAT}")
    frames = document.get("frames")
    if not isinstance(frames, list) or not 1 <= len(frames) <= MAX_FRAMES:
        raise ValueError(f"action group must contain 1 to {MAX_FRAMES} frames")

    neutral = solve_leg_xz(0, -0.10)
    ends, targets = [], []
    elapsed = 0
    for index, frame in enumerate(frames, start=1):
        if not isinstance(frame, dict):
            raise ValueError(f"frame {index} must be an object")
        duration, feet = frame.get("duration_ms"), frame.get("feet_cm")
        if type(duration) is not int or not 1 <= duration <= 10_000:
            raise ValueError(f"frame {index} duration must be an integer from 1 to 10000 ms")
        if not isinstance(feet, dict) or set(feet) != set(LEG_ORDER):
            raise ValueError(f"frame {index} must contain one x/z pair for each leg")
        angles = []
        for leg in LEG_ORDER:
            point = feet[leg]
            if not isinstance(point, list) or len(point) != 2:
                raise ValueError(f"frame {index} {leg} must be [x_cm, z_cm]")
            x, z = number(point[0], -15, 15), number(point[1], -15, -1)
            if x is None or z is None:
                raise ValueError(f"frame {index} {leg} needs x from -15 to 15 and z from -15 to -1 cm")
            try:
                solved = solve_leg_xz(x / 100, z / 100)
            except ValueError as error:
                raise ValueError(f"frame {index} {leg}: {error}") from error
            angles.extend(angle - reference for angle, reference in zip(solved, neutral))
        elapsed += duration
        ends.append(elapsed)
        targets.append(tuple(angles))
    if elapsed > MAX_DURATION_MS:
        raise ValueError("action group duration exceeds 120 seconds")
    return ServoAction(tuple(ends), tuple(targets))


def foot_reach_lesson() -> ServoAction:
    neutral = {leg: [0, -10] for leg in LEG_ORDER}
    reach = {**neutral, "front_left": [4, -8]}
    return coordinate_action({"format": FEET_FORMAT, "frames": [
        {"duration_ms": 700, "feet_cm": reach},
        {"duration_ms": 1000, "feet_cm": reach},
        {"duration_ms": 700, "feet_cm": neutral},
    ]})


COORDINATE_LESSONS = {"foot_reach": foot_reach_lesson()}


def read_coordinate_action(path: Path) -> ServoAction:
    if path.stat().st_size > MAX_FILE_BYTES:
        raise ValueError("coordinate action file exceeds 2 MiB")
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except (ValueError, RecursionError) as error:
        raise ValueError("invalid coordinate action JSON") from error
    return coordinate_action(document)


def inspect_database(path: Path) -> dict:
    """Describe SQLite tables and columns without reading any action values."""
    try:
        with closing(open_action_database(path)) as database:
            tables = database.execute(
                "SELECT name FROM sqlite_master WHERE type = 'table' AND name NOT GLOB 'sqlite_*' ORDER BY name"
            ).fetchall()
            return {"tables": [
                {"name": name, "columns": [
                    {"name": column, "type": declared_type}
                    for column, declared_type in database.execute(
                        "SELECT name, type FROM pragma_table_info(?)", (name,)
                    )
                ]}
                for (name,) in tables
            ]}
    except sqlite3.Error as error:
        raise ValueError("could not inspect SQLite action database") from error


def load_action_groups(directory: Path) -> dict[str, ServoAction]:
    actions = {}
    for path in sorted(directory.iterdir()):
        name = action_name(path.name)
        if name == path.name or not path.is_file() or path.is_symlink():
            continue
        try:
            if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,63}", name):
                raise ValueError("invalid action filename")
            if name in actions:
                raise ValueError("duplicate action name")
            if len(actions) >= MAX_FILES:
                raise ValueError(f"at most {MAX_FILES} files are supported")
            if path.name.endswith(COORDINATE_SUFFIX):
                actions[name] = read_coordinate_action(path)
            else:
                actions[name] = read_action_group(path)
        except (OSError, ValueError) as error:
            raise ValueError(f"{path.name}: {error}") from error
    return actions


def main():
    parser = argparse.ArgumentParser(description="Inspect the SQLite structure of a PuppyPi action file")
    parser.add_argument("file", type=Path)
    args = parser.parse_args()
    try:
        report = inspect_database(args.file)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{args.file.name}: {error}\n")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
