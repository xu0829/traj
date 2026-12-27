#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
exec docker run --rm --name faster_tracker_grid_preview --network host --read-only --tmpfs /tmp:rw,size=32m,mode=1777 --cap-drop ALL --security-opt no-new-privileges --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -v "$PWD:/ws:ro" -w /ws vins-noetic-arm64:v3 bash -ec 'source /ws/devel/setup.bash
exec timeout -s INT -k 3 600 python3 /ws/grid_preview.py'
