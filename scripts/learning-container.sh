#!/bin/bash
set -eo pipefail
source /opt/ros/humble/setup.bash
set -u

namespace=${PUPPYPI_LEARNING_NAMESPACE:-puppypi}
simulator=${PUPPYPI_BRIDGE_URL:-ws://simulator:9090}

python -m sim.learning_terminal --namespace "$namespace" &
terminal=$!

supervise_adapter() {
    local adapter=
    local status
    trap 'if [[ -n "$adapter" ]]; then kill "$adapter" 2>/dev/null || true; wait "$adapter" || true; fi; exit 0' TERM INT
    while true; do
        python -m examples.ros2_adapter --url "$simulator" --namespace "$namespace" --camera --learning &
        adapter=$!
        wait "$adapter" && status=0 || status=$?
        adapter=
        # argparse reports invalid startup settings with exit status 2.
        if [[ $status == 2 ]]; then return "$status"; fi
        sleep 1
    done
}

supervise_adapter &
supervisor=$!
trap 'kill "$terminal" "$supervisor" 2>/dev/null || true; wait "$terminal" "$supervisor" 2>/dev/null || true' EXIT
trap 'exit 0' TERM INT
wait -n "$terminal" "$supervisor"
