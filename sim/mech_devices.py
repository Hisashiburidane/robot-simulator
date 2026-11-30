"""Panel maintenance, stereo test tones, and a planar range-sensor bench."""

from dataclasses import dataclass
from math import cos, pi, sin

from sim.engine import TICK, header, transform, vector
from sim.world import Box

MECH = "/sim/mech"
MECH_FRAME = "mech_fighter"
SIDES = ("left", "right")
SET_BOOL = "std_srvs/srv/SetBool"
TRIGGER = "std_srvs/srv/Trigger"
ARMOR_OPEN = f"{MECH}/armored/set_open"
ARMOR_JAM = f"{MECH}/armored/set_jammed"
ARMOR_DIAGNOSTICS = f"{MECH}/armored/diagnostics"
SPEAKER_MOUNT = f"{MECH}/speakers/set_channel_mounted"
SPEAKER_CONFIG = f"{MECH}/speakers/configure"
SPEAKER_TESTS = {f"{MECH}/speakers/test_{side}": side for side in SIDES}
RVF_DEPLOY = f"{MECH}/rvf/set_deployed"
RVF_ENABLE = f"{MECH}/rvf/set_scanning"
RVF_PERIOD = f"{MECH}/rvf/set_period"
RVF_SCAN = f"{MECH}/rvf/scan"
RVF_FRAME = "rvf_radar"
RVF_MAST_FRAME = "rvf_mast"
CHANNEL_SWITCH_TYPE = "puppypi_lab_interfaces/srv/SetChannel"
SPEAKER_CONFIG_TYPE = "puppypi_lab_interfaces/srv/ConfigureSpeaker"
RVF_PERIOD_TYPE = "puppypi_lab_interfaces/srv/SetScanPeriod"
DEVICE_SERVICES = {
    ARMOR_OPEN: CHANNEL_SWITCH_TYPE,
    ARMOR_JAM: CHANNEL_SWITCH_TYPE,
    SPEAKER_MOUNT: CHANNEL_SWITCH_TYPE,
    SPEAKER_CONFIG: SPEAKER_CONFIG_TYPE,
    **dict.fromkeys(SPEAKER_TESTS, TRIGGER),
    RVF_DEPLOY: SET_BOOL,
    RVF_ENABLE: SET_BOOL,
    RVF_PERIOD: RVF_PERIOD_TYPE,
}

PANEL_STEPS = round(0.6 / TICK)
TONE_SECONDS = 1.4
RADAR_DEPLOY_STEPS = round(0.6 / TICK)
RADAR_BOXES = (
    Box(2.8, 0.0, 0.25, 4.2), Box(-2.8, 0.0, 0.25, 4.2),
    Box(0.0, 2.2, 5.8, 0.25), Box(0.0, -2.2, 5.8, 0.25),
    Box(1.1, 0.65, 0.30, 0.30),
)


def accessory_side(value):
    if value not in SIDES:
        raise ValueError("channel must be left or right")
    return value


@dataclass
class ArmorPanel:
    position: int = 0
    target: int = 0
    jammed: bool = False

    def set_open(self, enabled):
        if self.jammed:
            raise ValueError("panel is jammed; clear the fault and send the command again")
        self.target = PANEL_STEPS if enabled else 0

    def set_jammed(self, enabled):
        if enabled:
            self.target = self.position
        self.jammed = enabled

    def advance(self):
        self.position += (self.target > self.position) - (self.target < self.position)

    def snapshot(self):
        if self.jammed:
            state = "jammed"
        elif self.target != self.position:
            state = "moving"
        else:
            state = {0: "closed", PANEL_STEPS: "open"}.get(self.position, "held")
        return {"opening": self.position / PANEL_STEPS, "state": state}


def armor_diagnostics(sample_header, armor):
    status = []
    for side in SIDES:
        panel = armor[side]
        state = panel["state"] if armor["mounted"] else "unmounted"
        level = {"unmounted": 3, "jammed": 2, "held": 1}.get(state, 0)
        status.append({
            "level": level, "name": f"armored/{side}_panel", "message": state, "hardware_id": "sim_armored",
            "values": [{"key": "opening_ratio", "value": f"{panel['opening']:.3f}"}],
        })
    return {"header": {**sample_header, "frame_id": MECH_FRAME}, "status": status}


@dataclass
class Speaker:
    frequency: int
    mounted: bool = False
    gain: float = 0.6
    mute: bool = False
    ticks_remaining: int = 0

    def mount(self, enabled):
        self.mounted = enabled
        if not enabled:
            self.ticks_remaining = 0

    def configure(self, gain, mute):
        if not self.mounted:
            raise ValueError("mount this speaker first")
        if type(gain) not in (float, int) or not 0 <= gain <= 1:
            raise ValueError("gain must be between 0 and 1")
        self.gain, self.mute = float(gain), mute

    def test(self):
        if not self.mounted:
            raise ValueError("mount this speaker first")
        self.ticks_remaining = round(TONE_SECONDS / TICK)

    def snapshot(self):
        level = self.gain if self.mounted and self.ticks_remaining and not self.mute else 0.0
        return {"mounted": self.mounted, "gain": self.gain, "muted": self.mute,
                "level": level, "frequency": self.frequency if level else 0}


class ReconRadar:
    def __init__(self):
        self.deployed = False
        self.position = 0
        self.scanning = False
        self.yaw = 0.0
        self.period_ms = 500

    def deploy(self, enabled):
        if not enabled and self.scanning:
            raise ValueError("stop scanning before stowing the radar")
        self.deployed = enabled

    def start(self, enabled):
        if enabled and (not self.deployed or self.position != RADAR_DEPLOY_STEPS):
            raise ValueError("wait for the radar to finish deploying")
        self.scanning = enabled

    def set_period(self, period):
        if type(period) is not int or not 200 <= period <= 2000 or period % 100:
            raise ValueError("period_ms must be 200 to 2000 in 100 ms increments")
        self.period_ms = period

    def advance(self):
        target = RADAR_DEPLOY_STEPS if self.deployed else 0
        self.position += (target > self.position) - (target < self.position)
        if not self.position:
            self.yaw = 0.0
        elif self.scanning:
            self.yaw = (self.yaw + 1.2 * TICK) % (2 * pi)

    def snapshot(self, mounted):
        if not mounted:
            state = "unmounted"
        elif self.scanning:
            state = "scanning"
        elif self.deployed:
            state = "deployed" if self.position == RADAR_DEPLOY_STEPS else "deploying"
        else:
            state = "stowing" if self.position else "stowed"
        return {"mounted": mounted, "state": state, "extension": self.position / RADAR_DEPLOY_STEPS,
                "yaw": self.yaw, "period_ms": self.period_ms}

    def scan(self, ticks, stamp):
        period = self.period_ms / 1000
        if not self.scanning or ticks % round(period / TICK):
            return None
        first, increment, count = -pi / 3, pi / 90, 61
        origin_x, origin_y, maximum = -0.2, 0.0, 6.0
        ranges = []
        for index in range(count):
            angle = self.yaw + first + index * increment
            direction = cos(angle), sin(angle)
            distance = min(maximum, *(box.distance(origin_x, origin_y, *direction) for box in RADAR_BOXES))
            ranges.append(round(distance, 3))
        return {"header": header(stamp, RVF_FRAME), "angle_min": first,
                "angle_max": first + (count - 1) * increment, "angle_increment": increment,
                "scan_time": period, "time_increment": 0.0, "range_min": 0.05, "range_max": maximum,
                "ranges": ranges, "intensities": []}


def radar_transforms(stamp, radar):
    if not radar["mounted"]:
        return []
    return [
        transform(stamp, MECH_FRAME, RVF_MAST_FRAME, vector(-0.2, 0.0, 0.19 + 0.16 * radar["extension"])),
        transform(stamp, RVF_MAST_FRAME, RVF_FRAME, vector(), yaw=radar["yaw"]),
    ]
