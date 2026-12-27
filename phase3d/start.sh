#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p runs
docker run -d --name faster_tracker_3d --network host --cpus=.6 --cpu-shares=128 --read-only --tmpfs /tmp:rw,size=64m --cap-drop ALL --security-opt no-new-privileges --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -e OPENBLAS_NUM_THREADS=1 -v "$PWD:/app:ro" -v "$PWD/runs:/out" --log-opt max-size=5m --log-opt max-file=2 --entrypoint bash vins-noetic-arm64:v3 -c 'source /opt/ros/noetic/setup.bash; cd /app; python3 -B -m unittest test_live && exec python3 -Bu shadow.py'
