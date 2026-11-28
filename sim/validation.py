"""Run versioned validation cases and preserve their inputs and logs."""

from dataclasses import asdict, dataclass
import argparse
import importlib.metadata
import json
import os
from pathlib import Path
import subprocess
import sys
from time import perf_counter
from typing import Mapping, Protocol

from sim.experiments import source_revision


@dataclass(frozen=True)
class RunEvidence:
    case: str
    backend: str
    revision: str
    passed: bool
    artifacts: tuple[Path, ...]
    seed: int | None = None


class ValidationCase(Protocol):
    def run(self, output_dir: Path) -> RunEvidence: ...


class BackendReport(Protocol):
    """The fixed-step report exposed by the Python CLI and planned for Rust."""

    def step_report(self, steps: int) -> Mapping[str, object]: ...


class CommandValidationCase:
    def __init__(self, name: str, backend: str, command: list[str], *, seed=None, timeout=600):
        if not name or not isinstance(name, str) or len(name) > 80:
            raise ValueError("validation case name must be 1-80 characters")
        if not isinstance(backend, str) or not backend or len(backend) > 40:
            raise ValueError("validation backend is required")
        if not isinstance(command, list) or not command or any(not isinstance(item, str) or not item for item in command):
            raise ValueError("validation command must be a non-empty array of strings")
        if seed is not None and (type(seed) is not int or not 0 <= seed <= 0xFFFFFFFF):
            raise ValueError("validation seed must be an integer from 0 to 4294967295")
        if type(timeout) not in (float, int) or not 0 < timeout <= 86400:
            raise ValueError("validation timeout must be between 0 and 86400 seconds")
        self.name, self.backend, self.command = name, backend, command
        self.seed, self.timeout = seed, timeout

    def run(self, output_dir: Path) -> RunEvidence:
        output_dir.mkdir(parents=True, exist_ok=True)
        stdout_path, stderr_path = output_dir / f"{self.name}.stdout.log", output_dir / f"{self.name}.stderr.log"
        environment = os.environ.copy()
        if self.seed is not None:
            environment["PUPPYPI_SEED"] = str(self.seed)
        environment["PUPPYPI_REVISION"] = source_revision()
        started = perf_counter()
        timed_out = False
        try:
            completed = subprocess.run(self.command, cwd=Path.cwd(), env=environment,
                                       capture_output=True, text=True, timeout=self.timeout, check=False)
            code = completed.returncode
            stdout, stderr = completed.stdout, completed.stderr
        except subprocess.TimeoutExpired as error:
            timed_out, code = True, 124
            stdout = error.stdout.decode(errors="replace") if isinstance(error.stdout, bytes) else error.stdout or ""
            stderr = error.stderr.decode(errors="replace") if isinstance(error.stderr, bytes) else error.stderr or ""
        stdout_path.write_text(stdout, encoding="utf-8")
        stderr_path.write_text(stderr, encoding="utf-8")
        passed = code == 0 and not timed_out
        result = {
            "name": self.name, "backend": self.backend, "revision": environment["PUPPYPI_REVISION"],
            "python": sys.version.split()[0], "seed": self.seed,
            "ros_distro": environment.get("ROS_DISTRO"),
            "rmw_implementation": environment.get("RMW_IMPLEMENTATION"),
            "websockets_version": importlib.metadata.version("websockets"),
            "command": self.command, "timeout_seconds": self.timeout,
            "elapsed_seconds": perf_counter() - started, "exit_code": code,
            "timed_out": timed_out, "passed": passed,
            "artifacts": [stdout_path.name, stderr_path.name],
        }
        result_path = output_dir / f"{self.name}.json"
        result_path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        return RunEvidence(self.name, self.backend, environment["PUPPYPI_REVISION"], passed,
                           (stdout_path, stderr_path, result_path), self.seed)


class ValidationRunner:
    @staticmethod
    def load_manifest(path: Path) -> tuple[CommandValidationCase, ...]:
        try:
            document = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as error:
            raise ValueError(f"cannot load validation manifest {path}: {error}") from error
        if not isinstance(document, dict) or document.get("version") != 1 or not isinstance(document.get("cases"), list):
            raise ValueError("validation manifest must use version 1 and contain a cases list")
        cases = []
        for item in document["cases"]:
            if not isinstance(item, dict) or set(item) - {"name", "backend", "command", "seed", "timeout"}:
                raise ValueError("validation case contains unknown fields")
            cases.append(CommandValidationCase(item.get("name"), item.get("backend"), item.get("command"),
                                               seed=item.get("seed"), timeout=item.get("timeout", 600)))
        if not cases or len({case.name for case in cases}) != len(cases):
            raise ValueError("validation manifest must have uniquely named cases")
        return tuple(cases)

    @staticmethod
    def run(cases: tuple[CommandValidationCase, ...], output_dir: Path) -> tuple[RunEvidence, ...]:
        evidence = tuple(case.run(output_dir) for case in cases)
        summary = {
            "format": "puppypi-validation-report-v1", "revision": source_revision(),
            "python": sys.version.split()[0], "ros_distro": os.environ.get("ROS_DISTRO"),
            "rmw_implementation": os.environ.get("RMW_IMPLEMENTATION"),
            "passed": all(item.passed for item in evidence),
            "cases": [{**asdict(item), "artifacts": [path.name for path in item.artifacts]} for item in evidence],
        }
        (output_dir / "report.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    evidence = ValidationRunner.run(ValidationRunner.load_manifest(args.manifest), args.output)
    print(json.dumps({"passed": all(item.passed for item in evidence), "cases": len(evidence),
                      "output": str(args.output)}, indent=2))
    if not all(item.passed for item in evidence):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
