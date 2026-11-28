#!/bin/bash
set -eo pipefail

source /opt/ros/humble/setup.bash
set -u

scenario=validation/nav2-warehouse.json
map_dir=/workspace/runs/nav2-warehouse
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

python examples/ros2_adapter.py --url "$bridge_url" >runs/nav2-adapter.log 2>&1 &
adapter_pid=$!
ros2 launch examples/nav2_sim.launch.py map:="$map_dir/map.yaml" >runs/nav2-bringup.log 2>&1 &
nav2_pid=$!

if ! uv run --frozen python -m sim.validation \
    --manifest validation/nav2.json --output runs/nav2-validation; then
    tail -n 30 runs/nav2-adapter.log runs/nav2-bringup.log >&2
    smoke_log=runs/nav2-validation/ros2-humble-nav2-warehouse.stderr.log
    if [[ -s "$smoke_log" ]]; then
        tail -n 30 "$smoke_log" >&2
    fi
    exit 1
fi
