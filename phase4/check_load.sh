#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
docker run -i --rm --name tracker4_check --network none --read-only --tmpfs /tmp:rw,size=96m --cap-drop ALL --cpus 1 --memory 1350m --memory-swap 1350m --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -v "$PWD:/ws:ro" -w /ws vins-noetic-arm64:v3 bash -es <<'CHECK'
source /ws/devel/setup.bash
for obj in devel/lib/libplanning_nodelet.so devel/lib/libso3_controller_nodelet.so devel/lib/planning/traj_server; do
  test -f "$obj"
  if ldd -r "$obj" | grep -E 'not found|undefined symbol'; then exit 1; fi
done
roslaunch /ws/planner.launch > /tmp/load.log 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; tail -25 /tmp/load.log' EXIT
for i in {1..20}; do
  if timeout 2 rostopic echo -n 1 /experiment/planner/heartbeat 2>/dev/null; then break; fi
  sleep .3
done
timeout 5 rostopic echo -n 1 /experiment/planner/heartbeat
rosnode list
rosnode info /experiment/planner/manager
cat /sys/fs/cgroup/memory.current || true
CHECK
