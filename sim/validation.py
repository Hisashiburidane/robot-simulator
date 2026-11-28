"""Draft validation interfaces shared by future backend and hardware checks."""

from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Protocol


@dataclass(frozen=True)
class RunEvidence:
    case: str
    backend: str
    revision: str
    passed: bool
    artifacts: tuple[Path, ...]
    seed: int | None = None


# TODO(L5-02): Run each validation layer and store version, inputs, seed and logs as evidence.
class ValidationCase(Protocol):
    def run(self, output_dir: Path) -> RunEvidence: ...


class BackendReport(Protocol):
    """The fixed-step report exposed by the Python CLI and planned for Rust."""

    def step_report(self, steps: int) -> Mapping[str, object]: ...
