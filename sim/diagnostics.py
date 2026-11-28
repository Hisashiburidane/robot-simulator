"""Planned measurements emitted by the simulator and its transport."""

from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True)
class TickObservation:
    tick: int
    step_seconds: float
    active_connections: int
    queued_frames: int
    dropped_frames: int
    sampled_topics: tuple[str, ...]


# TODO(L5-03): Instrument runtime and queues, aggregate topic rates and add repeatable load runs.
class DiagnosticsSink(Protocol):
    def observe(self, sample: TickObservation) -> None: ...
