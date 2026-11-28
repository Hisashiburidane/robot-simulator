"""Draft interfaces for repeatable experiments using the existing v1 scenario documents."""

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Literal, Mapping, Protocol


@dataclass(frozen=True)
class ScheduledCommand:
    tick: int
    packet: Mapping[str, object]


# TODO(L2-02): Apply timed faults at sensor sampling and delivery, with seeded noise and dropouts.
@dataclass(frozen=True)
class SensorFault:
    topic: str
    kind: str
    start_tick: int
    end_tick: int | None
    settings: Mapping[str, object]


@dataclass(frozen=True)
class ExperimentSpec:
    name: str
    scenario: Mapping[str, object]
    ticks: int
    commands: tuple[ScheduledCommand, ...] = ()
    faults: tuple[SensorFault, ...] = ()


@dataclass(frozen=True)
class RecordedPacket:
    tick: int
    direction: Literal["input", "output"]
    packet: Mapping[str, object]


# TODO(L2-01): Load experiment files, validate their scenario and replay commands on fixed ticks.
class ExperimentRunner(Protocol):
    def run(self, spec: ExperimentSpec) -> Iterable[RecordedPacket]: ...


# TODO(L2-03): Persist inputs, outputs and run metadata, then connect replay and rosbag2.
class ExperimentRecording(Protocol):
    def write(self, path: Path, spec: ExperimentSpec, packets: Iterable[RecordedPacket]) -> None: ...

    def read(self, path: Path) -> tuple[ExperimentSpec, Iterable[RecordedPacket]]: ...


@dataclass(frozen=True)
class MetricResult:
    name: str
    value: float
    unit: str


# TODO(L2-04): Derive trajectory, map, navigation and timing metrics from recorded packets.
class Metric(Protocol):
    def measure(self, packets: Iterable[RecordedPacket]) -> MetricResult: ...


# TODO(L2-05): Add runnable course definitions with expected observations for each input mode.
@dataclass(frozen=True)
class CourseExperiment:
    spec: ExperimentSpec
    input_mode: Literal["synthetic", "built_in", "external"]
    expected_topics: tuple[str, ...]
    success_criteria: tuple[str, ...]
