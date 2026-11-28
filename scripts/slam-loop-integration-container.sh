#!/bin/bash
set -eo pipefail

source /opt/ros/humble/setup.bash
set -u

if [[ $# -eq 0 ]]; then
    exec uv run --frozen python -m sim.validation \
        --manifest validation/ros2-loop.json --output runs/slam-loop-validation
fi

route=validation/slam-loop-warehouse.json
bridge_url=ws://simulator:9090
output=/workspace/runs/slam-loop
mkdir -p "$output"
dpkg-query -W ros-humble-slam-toolbox >"$output/package-version.txt"

run_trial() (
    trial=$1
    trial_dir="$output/$trial"
    mkdir -p "$trial_dir"
    if [[ "$trial" == disabled ]]; then
        sed 's/do_loop_closing: true/do_loop_closing: false/' examples/slam_toolbox_loop.yaml >"$trial_dir/params.yaml"
    else
        cp examples/slam_toolbox_loop.yaml "$trial_dir/params.yaml"
    fi
    python examples/slam_loop_test.py prepare "$route" --bridge-url "$bridge_url"

    adapter_pid=
    slam_pid=
    cleanup() {
        if [[ -n "$slam_pid" ]]; then
            kill -INT "$slam_pid" 2>/dev/null || true
            wait "$slam_pid" 2>/dev/null || true
        fi
        if [[ -n "$adapter_pid" ]]; then
            kill "$adapter_pid" 2>/dev/null || true
            wait "$adapter_pid" 2>/dev/null || true
        fi
    }
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM

    python examples/ros2_adapter.py --url "$bridge_url" --namespace puppypi --ground-truth \
        >"$trial_dir/adapter.log" 2>&1 &
    adapter_pid=$!
    # Restore SIGINT for the background job so launch can shut down its ROS nodes.
    env --default-signal=INT ros2 launch examples/slam_toolbox_sim.launch.py slam_params_file:="$trial_dir/params.yaml" \
        >"$trial_dir/slam-toolbox.log" 2>&1 &
    slam_pid=$!

    if ! python examples/slam_loop_test.py drive "$route" --output "$trial_dir"; then
        tail -n 30 "$trial_dir/adapter.log" "$trial_dir/slam-toolbox.log" >&2
        return 1
    fi
)

run_trial disabled
run_trial enabled
python examples/slam_loop_test.py compare --output "$output"
