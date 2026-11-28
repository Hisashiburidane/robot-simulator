"""Bounded runtime measurements for the simulator and its transport."""

from collections import Counter, deque
from dataclasses import dataclass
from time import perf_counter
from typing import Protocol


@dataclass(frozen=True)
class TickObservation:
    tick: int
    step_seconds: float
    active_connections: int
    queued_frames: int
    dropped_frames: int
    sampled_topics: tuple[str, ...]


class DiagnosticsSink(Protocol):
    def observe(self, sample: TickObservation) -> None: ...


class RuntimeDiagnostics:
    """Keep a bounded tick window and cumulative topic/drop counters."""

    def __init__(self, *, history=500):
        self.samples = deque(maxlen=history)
        self.topic_frames = Counter()
        self.total_dropped = 0
        self.started_at = perf_counter()

    def observe(self, sample: TickObservation) -> None:
        self.samples.append(sample)
        self.topic_frames.update(sample.sampled_topics)
        self.total_dropped += sample.dropped_frames

    def report(self) -> dict:
        recent = list(self.samples)
        window_seconds = sum(item.step_seconds for item in recent)
        elapsed = max(perf_counter() - self.started_at, 1e-9)
        recent_topics = Counter(topic for item in recent for topic in item.sampled_topics)
        return {
            "tick": recent[-1].tick if recent else 0,
            "window_ticks": len(recent),
            "step_seconds_avg": sum(item.step_seconds for item in recent) / max(1, len(recent)),
            "step_seconds_max": max((item.step_seconds for item in recent), default=0.0),
            "active_connections": recent[-1].active_connections if recent else 0,
            "queued_frames": recent[-1].queued_frames if recent else 0,
            "dropped_frames_total": self.total_dropped,
            "topics": {topic: {"frames": count, "total_frames": self.topic_frames[topic],
                               "rate_hz": count / max(window_seconds, 1e-9)}
                       for topic, count in sorted(recent_topics.items())},
            "wall_time_seconds": elapsed,
        }
