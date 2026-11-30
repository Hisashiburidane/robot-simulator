#!/bin/bash
# Run after loading the ROS 2 environment. Use --graph-only for the simulator.
set -u

usage() {
    printf 'Usage: %s [--graph-only] [--hardware LABEL] [--firmware LABEL]\n' "$0"
}

graph_only=false
hardware=
firmware=
while (($#)); do
    case $1 in
        --graph-only) graph_only=true; shift ;;
        --hardware|--firmware)
            if (($# < 2)) || [[ -z $2 || $2 == --* || $2 == *$'\n'* || $2 == *$'\r'* ]]; then
                usage >&2
                exit 2
            fi
            if [[ $1 == --hardware ]]; then hardware=$2; else firmware=$2; fi
            shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done

if [[ -z ${ROS_DISTRO:-} ]] || ! command -v ros2 >/dev/null; then
    echo 'Load the PuppyPi ROS 2 environment before recording its interface inventory.' >&2
    exit 2
fi

failed=0
failed_sections=()
collect() {
    local label=$1
    shift
    printf '\n[%s]\n' "$label"
    if ! timeout 20s "$@"; then
        printf 'Could not collect %s\n' "$label" >&2
        failed=1
        failed_sections+=("$label")
    fi
}

printf '[platform]\n'
printf 'inventory_format=puppypi-ros-inventory-v1\n'
if [[ -r /etc/os-release ]]; then
    sed -n '/^PRETTY_NAME=/p' /etc/os-release
fi
printf 'architecture=%s\nros_distro=%s\nros_domain_id=%s\n' \
    "$(uname -m)" "$ROS_DISTRO" "${ROS_DOMAIN_ID:-0}"
printf 'captured_at_utc=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
if [[ -n $hardware ]]; then printf 'hardware=%s\n' "$hardware"; fi
if [[ -n $firmware ]]; then printf 'firmware=%s\n' "$firmware"; fi
if [[ -n ${RMW_IMPLEMENTATION:-} ]]; then
    printf 'rmw_implementation=%s\n' "$RMW_IMPLEMENTATION"
fi

if ! "$graph_only"; then
    collect vendor_package ros2 pkg xml puppy_control_msgs
    collect vendor_interfaces ros2 interface package puppy_control_msgs
fi
collect nodes ros2 node list --no-daemon
collect topics ros2 topic list --show-types --no-daemon
collect services ros2 service list --show-types --no-daemon
collect actions ros2 action list --show-types
if ((failed)); then
    printf '\n[collection]\nstatus=partial\nfailed_sections=%s\n' "${failed_sections[*]}"
else
    printf '\n[collection]\nstatus=complete\n'
fi
exit "$failed"
