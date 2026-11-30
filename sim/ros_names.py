"""Shared native graph names for the simulator adapter and learning catalog."""

import json
import re
from collections.abc import Iterable, Mapping

REMAPS_ENV = "PUPPYPI_LEARNING_REMAPS"
TOKEN = r"[A-Za-z_][A-Za-z0-9_]*"
RELATIVE_NAME = re.compile(rf"{TOKEN}(?:/{TOKEN})*")
ABSOLUTE_NAME = re.compile(rf"/{TOKEN}(?:/{TOKEN})*")
RESERVED = {"/clock", "/rosout", "/parameter_events"}


def parse_remaps(raw: str) -> dict[str, str]:
    """Parse the optional JSON object and reject duplicate or malformed rules."""
    def unique(pairs):
        result = {}
        for source, target in pairs:
            if source in result:
                raise ValueError(f"duplicate ROS remap source: {source}")
            result[source] = target
        return result

    if not raw.strip():
        return {}
    try:
        remaps = json.loads(raw, object_pairs_hook=unique)
    except json.JSONDecodeError as error:
        raise ValueError("ROS remaps must be a JSON object") from error
    if not isinstance(remaps, dict):
        raise ValueError("ROS remaps must be a JSON object")
    return remaps


class RosNames:
    def __init__(self, namespace: str, remaps: Mapping[str, str] | None = None):
        namespace = namespace.strip("/")
        if namespace and not RELATIVE_NAME.fullmatch(namespace):
            raise ValueError("invalid ROS namespace")
        self.prefix = f"/{namespace}" if namespace else ""
        self.remaps: dict[str, str] = {}
        for source, target in (remaps or {}).items():
            if not ABSOLUTE_NAME.fullmatch(source) or source in RESERVED:
                raise ValueError(f"invalid or reserved ROS remap source: {source}")
            if not isinstance(target, str) or not (RELATIVE_NAME.fullmatch(target) or ABSOLUTE_NAME.fullmatch(target)):
                raise ValueError(f"invalid ROS remap destination for {source}: {target!r}")
            resolved = target if target.startswith("/") else f"{self.prefix}/{target}"
            if resolved in RESERVED:
                raise ValueError(f"reserved ROS remap destination: {resolved}")
            self.remaps[source] = resolved

    def resolve(self, name: str) -> str:
        if name == "/clock":
            return name
        return self.remaps.get(name, self.prefix + name)

    def validate_endpoints(self, names: Iterable[str], *, require_known: bool = True) -> None:
        known = set(names)
        unknown = self.remaps.keys() - known
        if require_known and unknown:
            raise ValueError(f"ROS remap source is not enabled: {', '.join(sorted(unknown))}")
        resolved = {}
        for source in sorted(known):
            destination = self.resolve(source)
            if destination in resolved:
                raise ValueError(f"ROS remap collision: {resolved[destination]} and {source} both use {destination}")
            resolved[destination] = source
