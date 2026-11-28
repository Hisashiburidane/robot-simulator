"""Interfaces for the detailed PuppyPi model and optional hardware."""

from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Protocol

from sim.engine import Planar


@dataclass(frozen=True)
class RobotDescription:
    xacro: Path
    root_link: str


# TODO(L4-01): Load the PuppyPi description and connect a physics engine with ground contact.
class PhysicsBackend(Protocol):
    def reset(self, description: RobotDescription, initial_pose: Planar) -> None: ...

    def step(self, joint_targets_rad: Mapping[str, float], step_seconds: float) -> None: ...

    def ground_truth(self) -> Mapping[str, object]: ...


# TODO(L4-02): Translate gait targets to calibrated joint commands and expose measured feedback.
class JointController(Protocol):
    def targets(self, velocity: Planar, step_seconds: float) -> Mapping[str, float]: ...

    def observe(self, positions_rad: Mapping[str, float], stamp_ns: int) -> None: ...


# TODO(L4-03): Model sensor responses and gripper contact using the detailed physics state.
class SimulatedDevice(Protocol):
    def reset(self, seed: int) -> None: ...

    def sample(self, stamp_ns: int, physics: PhysicsBackend) -> Mapping[str, dict]: ...


# TODO(L4-04): Add accessory adapters and action file support for documented firmware versions.
class AccessoryAdapter(Protocol):
    def command(self, operation: str, arguments: Mapping[str, object]) -> Mapping[str, object]: ...
