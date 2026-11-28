"""Advance one PuppyPi simulation without a transport or an event loop."""

from sim.engine import TICK, Simulator, header
from sim.puppy import PuppyPi

STEP_NS = round(TICK * 1_000_000_000)
SAMPLE_TICKS = 5

class SimulationRuntime:
    def __init__(self, simulator: Simulator):
        self.simulator = simulator
        self.puppy = PuppyPi(simulator)
        self.paused = False
        self.rate = 1.0

    @property
    def sim_time_ns(self) -> int:
        return self.simulator.ticks * STEP_NS

    def pause(self) -> None:
        self.paused = True

    def resume(self) -> None:
        self.paused = False

    def set_rate(self, value) -> float:
        if type(value) not in (float, int) or not 0.1 <= value <= 4.0:
            raise ValueError("rate must be between 0.1 and 4.0")
        self.rate = float(value)
        return self.rate

    def advance(self, *, force: bool = False) -> bool:
        """Advance one fixed physics step; return false only when paused."""
        if self.paused and not force:
            return False
        self.puppy.update()
        self.simulator.advance()
        return True

    def sample(self, stamp_ns: int, requested_topics: set[str], *, external_map: bool) -> dict[str, dict]:
        samples = self.simulator.samples(stamp_ns)
        samples["/clock"] = {"clock": header(stamp_ns, "")["stamp"]}
        samples["/sim/state"].update({
            "sim_time_ns": self.sim_time_ns,
            "paused": self.paused,
            "rate": self.rate,
        })
        return self.puppy.samples(stamp_ns, samples, requested_topics, external_map)

    def static_transforms(self, stamp_ns: int) -> dict:
        """Return base-to-sensor edges; geometry uses SI units and radians."""
        return self.simulator.static_transforms(stamp_ns)
