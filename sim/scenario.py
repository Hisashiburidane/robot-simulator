"""Versioned, portable simulation scenario documents."""

from math import pi

from sim.engine import number
from sim.perception import COLORS
from sim.world import WORLD

SCENARIO_VERSION = 1
FIXTURE_KINDS = {"block", "ball", "tag", "stairs", "face", "person", "obstacle"}


def _keys(value, required, label):
    if not isinstance(value, dict) or value.keys() != required:
        raise ValueError(f"{label} fields must be {', '.join(sorted(required))}")


def _bounded(value, low, high, label):
    result = number(value, low, high)
    if result is None:
        raise ValueError(f"{label} must be between {low} and {high}")
    return result


def validate(document):
    """Return a normalized v1 document, without changing the running world."""
    _keys(document, {"version", "layout", "seed", "initial_pose", "sensor", "fixtures"}, "scenario")
    if type(document["version"]) is not int or document["version"] != SCENARIO_VERSION:
        raise ValueError(f"scenario version must be {SCENARIO_VERSION}")
    layout = document["layout"]
    if not isinstance(layout, str) or layout not in WORLD["layouts"]:
        raise ValueError("unknown scenario layout")
    seed = document["seed"]
    if type(seed) is not int or not 0 <= seed <= 0xFFFFFFFF:
        raise ValueError("scenario seed must be an integer from 0 to 4294967295")

    pose = document["initial_pose"]
    _keys(pose, {"x", "y", "yaw"}, "initial_pose")
    initial_pose = {
        "x": _bounded(pose["x"], -6.5, 6.5, "initial_pose.x"),
        "y": _bounded(pose["y"], -4.5, 4.5, "initial_pose.y"),
        "yaw": _bounded(pose["yaw"], -pi, pi, "initial_pose.yaw"),
    }

    sensor = document["sensor"]
    _keys(sensor, {"noise", "dropout", "drift"}, "sensor")
    settings = {
        "noise": _bounded(sensor["noise"], 0, 0.25, "sensor.noise"),
        "dropout": _bounded(sensor["dropout"], 0, 0.5, "sensor.dropout"),
        "drift": _bounded(sensor["drift"], 0, 0.25, "sensor.drift"),
    }

    fixtures = document["fixtures"]
    if not isinstance(fixtures, list) or len(fixtures) > 24:
        raise ValueError("scenario fixtures must be a list of at most 24 entities")
    normalized = []
    identities = set()
    for item in fixtures:
        _keys(item, {"id", "kind", "color", "x", "y", "size", "z"}, "fixture")
        identity, kind, color = item["id"], item["kind"], item["color"]
        if not isinstance(identity, str) or not identity or len(identity) > 64 or identity in identities:
            raise ValueError("fixture ids must be unique non-empty strings up to 64 characters")
        if not isinstance(kind, str) or kind not in FIXTURE_KINDS:
            raise ValueError(f"unknown fixture kind for {identity}")
        if not isinstance(color, str) or color not in COLORS:
            raise ValueError(f"unknown fixture color for {identity}")
        identities.add(identity)
        normalized.append({
            "id": identity,
            "kind": kind,
            "color": color,
            "x": _bounded(item["x"], -6.5, 6.5, f"fixture {identity}.x"),
            "y": _bounded(item["y"], -4.5, 4.5, f"fixture {identity}.y"),
            "size": _bounded(item["size"], 0.08, 1.4, f"fixture {identity}.size"),
            "z": _bounded(item["z"], 0, 1.5, f"fixture {identity}.z"),
        })

    return {
        "version": SCENARIO_VERSION,
        "layout": layout,
        "seed": seed,
        "initial_pose": initial_pose,
        "sensor": settings,
        "fixtures": normalized,
    }
