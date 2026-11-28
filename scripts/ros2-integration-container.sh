#!/bin/bash
set -euo pipefail

source /opt/ros/humble/setup.bash
export PYTHONPATH=/workspace
mkdir -p runs

python examples/ros2_adapter.py \
    --url ws://simulator:9090 \
    --namespace puppypi \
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
    use_sim_time:=true \
    slam_params_file:=/workspace/examples/slam_toolbox_ros2.yaml \
    >runs/slam-toolbox.log 2>&1 &
slam_pid=$!
trap 'kill "$slam_pid" "$adapter_pid" 2>/dev/null || true; wait "$slam_pid" 2>/dev/null || true; wait "$adapter_pid" 2>/dev/null || true' EXIT

uv run --frozen python -m sim.validation \
    --manifest validation/ros2.json \
    --output runs/ros2-validation
