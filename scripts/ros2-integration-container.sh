#!/bin/bash
set -eo pipefail

source /opt/ros/humble/setup.bash
set -u
export PYTHONPATH=/workspace
mkdir -p runs

python examples/ros2_adapter.py \
    --url ws://simulator:9090 \
    --namespace puppypi \
    --camera \
    >runs/ros2-adapter.log 2>&1 &
adapter_pid=$!
trap 'kill "$adapter_pid" 2>/dev/null || true; wait "$adapter_pid" 2>/dev/null || true' EXIT

for attempt in $(seq 1 60); do
    if ros2 topic list 2>/dev/null | grep -Fx /puppypi/scan >/dev/null; then
        break
    fi
    if ! kill -0 "$adapter_pid" 2>/dev/null; then
        cat runs/ros2-adapter.log
        exit 1
    fi
    sleep 1
done
if ! ros2 topic list 2>/dev/null | grep -Fx /puppypi/scan >/dev/null; then
    cat runs/ros2-adapter.log
    echo "adapter ROS 2 topics did not become available" >&2
    exit 1
fi

ros2 launch examples/slam_toolbox_sim.launch.py \
    >runs/slam-toolbox.log 2>&1 &
slam_pid=$!
trap 'kill "$slam_pid" "$adapter_pid" 2>/dev/null || true; wait "$slam_pid" 2>/dev/null || true; wait "$adapter_pid" 2>/dev/null || true' EXIT

if ! uv run --frozen python -m sim.validation \
    --manifest validation/ros2.json \
    --output runs/ros2-validation; then
    tail -n 30 runs/ros2-adapter.log runs/slam-toolbox.log >&2
    smoke_log=runs/ros2-validation/ros2-humble-slam-pure-sim.stderr.log
    if [[ -s "$smoke_log" ]]; then
        tail -n 30 "$smoke_log" >&2
    fi
    exit 1
fi
