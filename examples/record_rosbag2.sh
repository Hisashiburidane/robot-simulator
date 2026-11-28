#!/bin/sh
set -eu

if [ "$#" -ne 1 ]; then
  echo "usage: $0 <bag-name>" >&2
  exit 2
fi

exec ros2 bag record --storage sqlite3 -o "$1" \
  /clock /tf /tf_static /odom /scan /imu/data /joint_states \
  /map /sim/localization /sim/ground_truth /cmd_vel /cmd_vel_nav \
  /image_raw /image_raw/compressed /camera_info /ultrasonic /touch
