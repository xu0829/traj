#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
docker run --rm --init --network none --read-only --tmpfs /tmp:rw,size=128m,mode=1777 --tmpfs /exchange:rw,mode=1777 --cap-drop ALL --cpus 2 --memory 1500m --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -v "$PWD:/ws:ro" -v "$PWD/runs/4b_20261226_194628_vmdu:/record:ro" -w /ws vins-noetic-arm64:v3 bash -ec '
source /ws/devel/setup.bash
mkdir -p /tmp/.ros/log
roscore >/tmp/master 2>&1 &
python3 -Bu plan_worker.py >/tmp/worker 2>&1 &
trap "tail -30 /tmp/worker" EXIT
python3 -B plan_replay.py'
