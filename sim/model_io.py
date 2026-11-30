"""Validation for image model results carried by std_msgs/msg/String."""

import json
from math import isfinite


def parse_detection_report(raw: object) -> str:
    if not isinstance(raw, str) or len(raw) > 16_384:
        raise ValueError("detection report must be JSON text of at most 16384 characters")
    try:
        report = json.loads(raw)
    except (ValueError, RecursionError) as error:
        raise ValueError("invalid detection report JSON") from error
    if not isinstance(report, dict):
        raise ValueError("detection report must be an object")
    model, stamp, detections = (report.get(key) for key in ("model", "stamp", "detections"))
    if not isinstance(model, str) or not model.strip() or len(model) > 64:
        raise ValueError("model must be a name of 1 to 64 characters")
    if not isinstance(stamp, dict) or type(stamp.get("sec")) is not int or type(stamp.get("nanosec")) is not int:
        raise ValueError("stamp must contain the camera message sec and nanosec")
    if not (0 <= stamp["sec"] <= 2**31 - 1 and 0 <= stamp["nanosec"] < 1_000_000_000):
        raise ValueError("invalid camera timestamp")
    if not isinstance(detections, list) or len(detections) > 32:
        raise ValueError("detections must be an array of at most 32 entries")
    normalized = []
    for detection in detections:
        if not isinstance(detection, dict):
            raise ValueError("each detection must be an object")
        label, score, bounds = (detection.get(key) for key in ("label", "score", "bbox"))
        if not isinstance(label, str) or not label.strip() or len(label) > 64:
            raise ValueError("detection label must contain 1 to 64 characters")
        if not unit_number(score):
            raise ValueError("detection score must be between 0 and 1")
        if (not isinstance(bounds, list) or len(bounds) != 4 or not all(map(unit_number, bounds))
                or bounds[0] >= bounds[2] or bounds[1] >= bounds[3]):
            raise ValueError("bbox must be [x_min, y_min, x_max, y_max] in normalized image coordinates")
        normalized.append({"label": label, "score": score, "bbox": bounds})
    return json.dumps({
        "model": model, "stamp": {"sec": stamp["sec"], "nanosec": stamp["nanosec"]},
        "detections": normalized,
    }, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def unit_number(value: object) -> bool:
    return type(value) in (int, float) and 0 <= value <= 1 and isfinite(value)
