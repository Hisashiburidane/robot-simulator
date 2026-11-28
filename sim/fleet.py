"""Draft boundary for stepping several robots in a shared scene."""

from dataclasses import dataclass
from typing import Mapping, Protocol

from sim.engine import Planar


@dataclass(frozen=True)
class RobotSpawn:
    namespace: str
    initial_pose: Planar


# TODO(L5-01): Route commands by namespace and resolve cross-robot collisions in one world step.
class FleetRuntime(Protocol):
    def reset(self, scenario: Mapping[str, object], robots: tuple[RobotSpawn, ...]) -> None: ...

    def advance(self) -> bool: ...

    def sample(self) -> Mapping[str, Mapping[str, dict]]: ...
