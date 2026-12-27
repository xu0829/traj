#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
docker exec -w /tmp faster_tracker_3d bash -c 'source /opt/ros/noetic/setup.bash; timeout 6 rostopic echo -n1 /phase3/view/status/data' | grep -q READY || { echo 'Not READY: check VINS, map and disarmed state';exit 1; }
exec bash ../phase2b/check.sh "${1:-300}"
