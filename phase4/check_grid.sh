#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
docker run --rm -i --network none --read-only --tmpfs /tmp:rw,exec,size=128m,mode=1777 --cap-drop ALL --cpus 1 --memory 1350m --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -v "$PWD:/ws:ro" -w /ws vins-noetic-arm64:v3 bash -es <<'CHECK'
source /ws/devel/setup.bash
g++ -std=c++14 -O1 -I/usr/include/eigen3 -Idevel/include -Isrc/mapping/include check_grid.cpp $(pkg-config --cflags --libs roscpp) -o /tmp/check_grid
roslaunch /ws/planner_shadow.launch >/tmp/load.log 2>&1 &
launch=$!
trap 'kill -INT "$launch" 2>/dev/null || true; tail -5 /tmp/load.log' EXIT
for i in {1..20}; do
  if timeout 2 rostopic echo -n1 /experiment/planner/heartbeat 2>/dev/null; then break; fi
done
python3 /ws/shadow_grid.py &
timeout 16 /tmp/check_grid
timeout 6 rosnode info /experiment/planner/manager | grep -A3 'topic: /drone0/gridmap_inflate' | grep -F 'to: /shadow_grid'
timeout 5 rostopic echo -n1 /experiment/planner/heartbeat
CHECK
