"""Simulation-time devices for the generic variable-fighter workbench."""

from math import exp

from sim.engine import TICK, header

MECH = "/sim/mech"
MECH_STATE = f"{MECH}/state"
FOLD_ACTION = f"{MECH}/fold/run"
FOLD_TYPE = "puppypi_lab_interfaces/action/Fold"
SUPER_POWER = "super_power"
ADAPTER_NODE = "/puppypi_sim_adapter"
MECH_BAY_STEPS = round(0.6 / TICK)
MECH_LIGHT_STEPS = round(1.2 / TICK)
AMBIENT_C = 25.0
TRIP_C = 75.0
RESET_C = 45.0
MAX_RPM = 12_000

MECH_TELEMETRY = {
    f"{MECH}/packs": ("std_msgs/msg/String", ("packs",)),
    f"{MECH}/super/state": ("std_msgs/msg/String", ("super", "state")),
    f"{MECH}/super/power": ("std_msgs/msg/UInt8", ("super", "power")),
    f"{MECH}/super/rpm": ("std_msgs/msg/UInt16", ("super", "rpm")),
    f"{MECH}/super/temperature": ("sensor_msgs/msg/Temperature", ("super", "temperature")),
    f"{MECH}/fold/phase": ("std_msgs/msg/String", ("fold", "phase")),
    f"{MECH}/fold/progress": ("std_msgs/msg/Float64", ("fold", "progress")),
}
MECH_TOPICS = {MECH_STATE: "puppypi_lab/MechStateV1",
               **{topic: kind for topic, (kind, _) in MECH_TELEMETRY.items()}}
MOUNT_SERVICES = {f"{MECH}/{pack}/set_mounted": pack for pack in ("super", "fold")}
RESET_SUPER = f"{MECH}/super/reset_fault"
SET_SUPER = f"{MECH}/super/set_power"
START_FOLD = f"{MECH}/fold/start"
CANCEL_FOLD = f"{MECH}/fold/cancel"
MECH_SERVICES = {
    **dict.fromkeys(MOUNT_SERVICES, "std_srvs/srv/SetBool"),
    RESET_SUPER: "std_srvs/srv/Trigger",
    SET_SUPER: "puppypi_lab/srv/SetSuperPower",
    START_FOLD: "puppypi_lab/srv/StartFold",
    CANCEL_FOLD: "puppypi_lab/srv/CancelFold",
}


def telemetry_samples(state):
    for topic, (kind, path) in MECH_TELEMETRY.items():
        value = state
        for field in path:
            value = value[field]
        if kind == "sensor_msgs/msg/Temperature":
            yield topic, {"header": state["header"], "temperature": value, "variance": 0.0}
        else:
            yield topic, {"data": value}


class MechAccessories:
    def __init__(self):
        self.mounted = {"super": False, "fold": False}
        self.power = 0
        self.rpm = 0.0
        self.temperature = AMBIENT_C
        self.overheated = False
        self.fold_goal = None
        self.fold_outcome = None
        self.fold_phase = "unmounted"
        self.fold_progress = 0.0
        self.fold_elapsed = 0
        self.fold_ticks = 0
        self.bay_target = False
        self.bay_steps = 0
        self.light_until = 0

    @property
    def folding(self):
        return self.fold_phase in ("checking", "charging")

    def mount(self, pack, enabled):
        if self.mounted[pack] == enabled:
            return
        if not enabled and pack == "super" and (self.power or self.rpm >= 100 or self.overheated):
            raise ValueError("set power to 0, wait for the rotor to stop and clear any fault before removing Super")
        if not enabled and pack == "fold" and self.folding:
            raise ValueError("wait for the Fold goal to finish or cancel it before removing Fold")
        self.mounted[pack] = enabled
        if pack == "fold":
            self.fold_phase = "standby" if enabled else "unmounted"
            self.fold_progress = 0.0

    def set_power(self, percent):
        if type(percent) is not int or not 0 <= percent <= 100:
            raise ValueError("super_power must be an integer from 0 to 100")
        if percent and not self.mounted["super"]:
            raise ValueError("mount Super Pack before setting power")
        if percent and self.overheated:
            raise ValueError("overheat protection is latched; set power to 0 and clear the fault")
        self.power = percent

    def reset_fault(self):
        if not self.mounted["super"]:
            raise ValueError("Super Pack is not mounted")
        if not self.overheated:
            return "no fault is latched"
        if self.power or self.temperature > RESET_C:
            raise ValueError(f"set power to 0 and wait for temperature to reach {RESET_C:g} °C or lower")
        self.overheated = False
        return "overheat protection cleared"

    def start_fold(self, goal, charge_seconds):
        if not isinstance(goal, str) or not goal or len(goal) > 64:
            raise ValueError("Fold requires a goal ID")
        if type(charge_seconds) not in (int, float) or not 2 <= charge_seconds <= 12:
            raise ValueError("charge_seconds must be between 2 and 12")
        if not self.mounted["fold"]:
            raise ValueError("mount Fold Booster before sending a goal")
        if self.folding:
            raise ValueError("Fold Booster already has an active goal")
        self.fold_goal = goal
        self.fold_outcome = "running"
        self.fold_ticks = round(charge_seconds / TICK)
        self.fold_elapsed = 0
        self.fold_progress = 0.0
        self.fold_phase = "checking"

    def cancel_fold(self, goal):
        if not self.folding or goal != self.fold_goal:
            raise ValueError("that Fold goal is no longer active")
        self.fold_phase = "standby"
        self.fold_progress = 0.0
        self.fold_outcome = "canceled"

    def advance(self):
        demand = 0.0 if self.overheated else self.power / 100
        self.rpm += (MAX_RPM * demand - self.rpm) * (1 - exp(-TICK / 0.55))
        equilibrium = AMBIENT_C + 85 * demand ** 2
        self.temperature += (equilibrium - self.temperature) * (1 - exp(-TICK / 4.0))
        if self.temperature >= TRIP_C:
            self.overheated = True
        if self.folding:
            self.fold_elapsed += 1
            charge = self.fold_elapsed - round(0.5 / TICK)
            if charge >= 0:
                self.fold_progress = min(1.0, charge / self.fold_ticks)
                self.fold_phase = "complete" if self.fold_progress == 1 else "charging"
                if self.fold_phase == "complete":
                    self.fold_outcome = "succeeded"
        if self.bay_target:
            self.bay_steps = min(MECH_BAY_STEPS, self.bay_steps + 1)
        else:
            self.bay_steps = max(0, self.bay_steps - 1)

    def snapshot(self, ticks, stamp):
        super_state = "unmounted"
        if self.mounted["super"]:
            super_state = "overheated" if self.overheated else "running" if self.power else "standby"
        return {
            "header": header(stamp, ""),
            "packs": " + ".join(pack for pack, installed in self.mounted.items() if installed) or "none",
            "super": {"mounted": self.mounted["super"], "state": super_state, "power": self.power,
                      "rpm": round(self.rpm), "temperature": round(self.temperature, 2)},
            "fold": {"mounted": self.mounted["fold"], "phase": self.fold_phase,
                     "progress": self.fold_progress, "goal": self.fold_goal, "outcome": self.fold_outcome},
            "bay_opening": self.bay_steps / MECH_BAY_STEPS,
            "light_active": ticks < self.light_until,
        }
