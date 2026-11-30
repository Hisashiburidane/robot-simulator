"""Compare two saved ROS 2 interface inventories without connecting to either graph."""

import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import re
from xml.etree import ElementTree


KINDS = {"topics": "topic", "services": "service", "actions": "action"}
NAME = r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*"
TYPE = r"[A-Za-z0-9_]+/(?:msg|srv|action)/[A-Za-z0-9_]+"
ROW = re.compile(rf"({NAME})\s+\[([^\]]+)\]")
SECTION = re.compile(r"\[([a-z_]+)\]")
SHARED_TOPICS = {"/clock", "/tf", "/tf_static"}
INTERNAL_TOPICS = {"/rosout", "/parameter_events"}


@dataclass(frozen=True)
class Interface:
    name: str
    types: tuple[str, ...]


@dataclass
class Inventory:
    platform: dict[str, str]
    capture_status: str
    failed_sections: list[str]
    vendor_version: str | None
    vendor_interfaces: list[str]
    interfaces: dict[tuple[str, str], Interface]


def keys(lines: list[str]) -> dict[str, str]:
    return dict(line.split("=", 1) for line in lines if "=" in line)


def parse_inventory(raw: str) -> Inventory:
    sections: dict[str, list[str]] = {}
    current = None
    for line in map(str.strip, raw.splitlines()):
        match = SECTION.fullmatch(line)
        if match:
            current = match[1]
            if current in sections:
                raise ValueError(f"duplicate [{current}] section")
            sections[current] = []
        elif current and line:
            sections[current].append(line)

    missing = KINDS.keys() - sections.keys()
    if missing:
        raise ValueError(f"missing graph sections: {', '.join(sorted(missing))}")
    platform = keys(sections.get("platform", []))
    capture = keys(sections.get("collection", []))
    status = capture.get("status", "incomplete" if "inventory_format" in platform else "legacy")
    failed = capture.get("failed_sections", "").split()
    non_graph_sections = {"vendor_package", "vendor_interfaces", "nodes"}
    if status not in ("complete", "legacy") and not (
        status == "partial" and failed and set(failed) <= non_graph_sections
    ):
        raise ValueError(f"collection was {status}" + (f": {' '.join(failed)}" if failed else ""))
    interfaces = {}
    for section, kind in KINDS.items():
        for line in sections[section]:
            match = ROW.fullmatch(line)
            if not match:
                raise ValueError(f"unrecognized [{section}] row: {line}")
            name = match[1]
            types = tuple(sorted(set(map(str.strip, match[2].split(",")))))
            if any(not re.fullmatch(TYPE, value) for value in types):
                raise ValueError(f"invalid interface type for {name}")
            identity = kind, name
            if identity in interfaces:
                raise ValueError(f"duplicate {kind} {name}")
            interfaces[identity] = Interface(name, types)
    if not interfaces:
        raise ValueError("no ROS interfaces were captured")

    package = sections.get("vendor_package")
    version = None
    if package and "vendor_package" not in failed:
        try:
            version = ElementTree.fromstring("\n".join(package)).findtext("version")
        except ElementTree.ParseError as error:
            raise ValueError("invalid puppy_control_msgs package XML") from error
    vendor_interfaces = [] if "vendor_interfaces" in failed else sorted(
        value for value in sections.get("vendor_interfaces", []) if re.fullmatch(TYPE, value)
    )
    return Inventory(platform, status, failed, version, vendor_interfaces, interfaces)


def select_graph(inventory: Inventory, namespace: str) -> dict[tuple[str, str], Interface]:
    prefix = namespace.rstrip("/")
    if prefix and not re.fullmatch(NAME, prefix):
        raise ValueError("namespace must be / or an absolute ROS namespace")
    selected = {}
    nested = {}
    for (kind, name), entry in inventory.interfaces.items():
        if kind == "topic" and name in INTERNAL_TOPICS:
            continue
        if prefix and name.startswith(prefix + "/"):
            nested[kind, name[len(prefix):]] = entry
        elif not prefix or (kind == "topic" and name in SHARED_TOPICS):
            selected[kind, name] = entry
    if prefix and not nested:
        raise ValueError(f"no graph interfaces found under {prefix}")
    return {**selected, **nested}


def parse_mappings(values: list[str]) -> dict[tuple[str, str], tuple[str, str]]:
    mappings = {}
    for value in values:
        match = re.fullmatch(rf"(topic|service|action):({NAME})=({NAME})", value)
        if not match:
            raise ValueError(f"invalid mapping {value!r}; expected topic:/sim_name=/hardware_name")
        kind, source, target = match.groups()
        source_key, target_key = (kind, source), (kind, target)
        if source_key in mappings or target_key in mappings.values():
            raise ValueError(f"duplicate mapping source or destination: {value}")
        mappings[source_key] = target_key
    return mappings


def compare(simulator: Inventory, hardware: Inventory, *, sim_namespace="/puppypi",
            hardware_namespace="/", mappings: list[str] | None = None) -> dict:
    sim_graph = select_graph(simulator, sim_namespace)
    hardware_graph = select_graph(hardware, hardware_namespace)
    aliases = parse_mappings(mappings or [])
    unknown = aliases.keys() - sim_graph.keys()
    if unknown:
        raise ValueError("mapping source not in simulator: " + ", ".join(name for _, name in sorted(unknown)))
    targets = [aliases.get(key, key) for key in sim_graph]
    if len(set(targets)) != len(targets):
        raise ValueError("multiple simulator interfaces resolve to the same hardware interface")

    def row(kind, source, target, status, *, requested_hardware=None):
        return {"kind": kind, "status": status, "simulator": asdict(source) if source else None,
                "hardware": asdict(target) if target else None, "requested_hardware": requested_hardware}

    rows = []
    for kind, name in sorted(sim_graph):
        left = sim_graph[kind, name]
        target = aliases.get((kind, name), (kind, name))
        right = hardware_graph.get(target)
        if right is None:
            rows.append(row(kind, left, None, "simulator_only", requested_hardware=target[1]))
        else:
            if len(left.types) > 1 or len(right.types) > 1:
                status = "multiple_types"
            else:
                status = "same_type" if left.types == right.types else "different_type"
            rows.append(row(kind, left, right, status))
    for kind, name in sorted(hardware_graph.keys() - set(targets)):
        rows.append(row(kind, None, hardware_graph[kind, name], "hardware_only"))

    def metadata(inventory, namespace):
        return {"namespace": namespace, "platform": inventory.platform, "capture_status": inventory.capture_status,
                "failed_sections": inventory.failed_sections,
                "puppy_control_msgs_version": inventory.vendor_version,
                "puppy_control_msgs_interfaces": inventory.vendor_interfaces}

    return {"format": "puppypi-ros-inventory-comparison-v1",
            "simulator": metadata(simulator, sim_namespace), "hardware": metadata(hardware, hardware_namespace),
            "counts": dict(sorted(Counter(row["status"] for row in rows).items())),
            "interfaces": rows}


def render(report: dict) -> str:
    def format_entry(entry):
        return f"{entry['name']} [{', '.join(entry['types'])}]" if entry else "—"

    lines = ["ROS 2 interface comparison"]
    for side in ("simulator", "hardware"):
        meta = report[side]
        platform = meta["platform"]
        lines.append(f"{side}: {platform.get('hardware', 'unknown hardware')} · namespace={meta['namespace']} · "
                     f"ROS={platform.get('ros_distro', 'unknown')} · "
                     f"firmware={platform.get('firmware', 'unknown')} · capture={meta['capture_status']} · "
                     f"puppy_control_msgs={meta['puppy_control_msgs_version'] or 'unknown'}")
        if meta["failed_sections"]:
            lines.append(f"  missing capture sections: {', '.join(meta['failed_sections'])}")
    lines.append("")
    lines.append(" · ".join(f"{status}={count}" for status, count in report["counts"].items()))
    lines.append("")
    for item in report["interfaces"]:
        destination = format_entry(item["hardware"])
        if item["status"] == "simulator_only":
            destination = f"{item['requested_hardware']} (not observed)"
        lines.append(f"{item['status']:16} {item['kind']:7} "
                     f"{format_entry(item['simulator'])} → {destination}")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("simulator", type=Path, help="simulator inventory text")
    parser.add_argument("hardware", type=Path, help="hardware inventory text")
    parser.add_argument("--sim-namespace", default="/puppypi")
    parser.add_argument("--hardware-namespace", default="/")
    parser.add_argument("--map", action="append", default=[], metavar="KIND:/SIM=/HARDWARE")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()

    def read(path):
        try:
            return parse_inventory(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as error:
            parser.exit(1, f"{path}: {error}\n")

    try:
        report = compare(read(args.simulator), read(args.hardware), sim_namespace=args.sim_namespace,
                         hardware_namespace=args.hardware_namespace, mappings=args.map)
    except ValueError as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(report, ensure_ascii=False, indent=2) if args.json else render(report))


if __name__ == "__main__":
    main()
