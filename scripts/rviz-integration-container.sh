#!/bin/bash
set -eo pipefail

cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
set -u

export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
export LIBGL_ALWAYS_SOFTWARE=1
export QT_X11_NO_MITSHM=1
export QT_SCALE_FACTOR=1
export LC_ALL=C.UTF-8
export DISPLAY=:99

output=/workspace/runs/rviz-validation
mkdir -p "$output"
Xvfb "$DISPLAY" -screen 0 1280x960x24 -nolisten tcp >"$output/xvfb.log" 2>&1 &
display_pid=$!
trap 'kill "$display_pid" 2>/dev/null || true; wait "$display_pid" 2>/dev/null || true' EXIT

for _ in $(seq 1 100); do
    if xdotool getdisplaygeometry >/dev/null 2>&1; then
        python -m scripts.rviz_integration --output "$output"
        exit
    fi
    kill -0 "$display_pid" 2>/dev/null || break
    sleep 0.1
done
cat "$output/xvfb.log" >&2
echo 'Xvfb did not start' >&2
exit 1
