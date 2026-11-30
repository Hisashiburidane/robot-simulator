"""Read and interpolate the supported eight-channel PWM action database layout."""

from bisect import bisect_right
from contextlib import closing
from dataclasses import dataclass
from pathlib import Path
import re
import sqlite3

SUFFIXES = (".d6a", ".d6ac")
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


def read_action_group(path: Path) -> ServoAction:
    if path.stat().st_size > MAX_FILE_BYTES:
        raise ValueError("action database exceeds 2 MiB")
    try:
        with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as database:
            database.execute("PRAGMA trusted_schema=OFF")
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


def load_action_groups(directory: Path) -> dict[str, ServoAction]:
    actions = {}
    for path in sorted(directory.iterdir()):
        if path.suffix not in SUFFIXES or not path.is_file() or path.is_symlink():
            continue
        name = path.stem
        try:
            if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,63}", name):
                raise ValueError("invalid action filename")
            if name in actions:
                raise ValueError("duplicate action name")
            if len(actions) >= MAX_FILES:
                raise ValueError(f"at most {MAX_FILES} files are supported")
            actions[name] = read_action_group(path)
        except (OSError, ValueError) as error:
            raise ValueError(f"{path.name}: {error}") from error
    return actions
