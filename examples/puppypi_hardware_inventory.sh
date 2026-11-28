#!/bin/bash
# Run on the PuppyPi after loading its ROS 2 distribution and vendor workspace.
set -u

if [[ -z ${ROS_DISTRO:-} ]] || ! command -v ros2 >/dev/null; then
    echo 'Load the PuppyPi ROS 2 environment before recording its interface inventory.' >&2
    exit 2
fi

failed=0
collect() {
    local label=$1
    shift
    printf '\n[%s]\n' "$label"
    if ! timeout 20s "$@"; then
        printf 'Could not collect %s\n' "$label" >&2
        failed=1
    fi
}

printf '[platform]\n'
if [[ -r /etc/os-release ]]; then
    sed -n '/^PRETTY_NAME=/p' /etc/os-release
fi
printf 'architecture=%s\nros_distro=%s\nros_domain_id=%s\n' \
    "$(uname -m)" "$ROS_DISTRO" "${ROS_DOMAIN_ID:-0}"
if [[ -n ${RMW_IMPLEMENTATION:-} ]]; then
    printf 'rmw_implementation=%s\n' "$RMW_IMPLEMENTATION"
fi

collect vendor_package ros2 pkg xml puppy_control_msgs
collect vendor_interfaces ros2 interface package puppy_control_msgs
collect nodes ros2 node list --no-daemon
collect topics ros2 topic list --show-types --no-daemon
collect services ros2 service list --show-types --no-daemon
collect actions ros2 action list --show-types
exit "$failed"
