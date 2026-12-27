#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
docker run --name tracker4_build --rm --network none --cpus 1 --memory 1650m --memory-swap 3200m --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$PWD:/ws" -w /ws vins-noetic-arm64:v3 bash -c 'source /opt/ros/noetic/setup.bash && catkin_make -j1 -DCATKIN_ENABLE_TESTING=OFF' >build.log 2>&1 || { tail -40 build.log; exit 1; }
tail -10 build.log
