#!/bin/bash
set -eo pipefail

source /opt/ros/humble/setup.bash
set -u

case "${1:-warehouse}" in
    warehouse)
        case_name=nav2-warehouse
        manifest=validation/nav2.json
        run_name=nav2
        ;;
    recovery)
        case_name=nav2-corridor
        manifest=validation/nav2-recovery.json
        run_name=nav2-recovery
        ;;
    *)
        echo "Expected warehouse or recovery" >&2
        exit 2
        ;;
esac

scenario="validation/$case_name.json"
map_dir="/workspace/runs/$case_name"
bridge_url=ws://simulator:9090
python examples/nav2_prepare.py "$scenario" --output "$map_dir" --bridge-url "$bridge_url"

adapter_pid=
nav2_pid=
cleanup() {
    if [[ -n "$nav2_pid" ]]; then
        kill -INT "$nav2_pid" 2>/dev/null || true
        wait "$nav2_pid" 2>/dev/null || true
    fi
    if [[ -n "$adapter_pid" ]]; then
        kill "$adapter_pid" 2>/dev/null || true
        wait "$adapter_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

adapter_log="runs/$run_name-adapter.log"
bringup_log="runs/$run_name-bringup.log"
validation_dir="runs/$run_name-validation"
python examples/ros2_adapter.py --url "$bridge_url" >"$adapter_log" 2>&1 &
adapter_pid=$!
# Restore SIGINT for the background job so launch can shut down its ROS nodes.
env --default-signal=INT ros2 launch examples/nav2_sim.launch.py map:="$map_dir/map.yaml" >"$bringup_log" 2>&1 &
nav2_pid=$!

if ! uv run --frozen python -m sim.validation \
    --manifest "$manifest" --output "$validation_dir"; then
    tail -n 30 "$adapter_log" "$bringup_log" >&2
    for smoke_log in "$validation_dir"/*.stderr.log; do
        if [[ -s "$smoke_log" ]]; then
            tail -n 30 "$smoke_log" >&2
        fi
    done
    exit 1
fi
