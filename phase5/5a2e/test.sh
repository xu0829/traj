#!/bin/bash
set -eu
cd "$(dirname "$0")"
sha256sum --quiet -c SHA256SUMS
here=$PWD
(cd ../.. && sha256sum --quiet -c "$here/base.sha256")
docker run --rm --init --network none --read-only --tmpfs /tmp:rw,size=128m,mode=1777 --tmpfs /out:rw,mode=1777 --tmpfs /state:rw,mode=1777 --tmpfs /exchange:rw,mode=1777 --cap-drop ALL --security-opt=no-new-privileges --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -e OPENBLAS_NUM_THREADS=1 -v "$PWD:/light:ro" -v "$PWD/../../phase2:/two:ro" -v "$PWD/../../phase2b:/ekf:ro" -v "$PWD/../../phase3d:/three:ro" -v "$PWD/../runs/rec90_20261228_191056_hJwe/live.bag:/test.bag:ro" --entrypoint bash vins-noetic-arm64:v3 -ec '
source /opt/ros/noetic/setup.bash
export PYTHONPATH=/light:/two:/ekf:/three:$PYTHONPATH
python3 -B /two/test_math.py
python3 -B -m unittest test_tracker test_live
mkdir -p /tmp/.ros/log
roscore >/tmp/core 2>&1 &
timeout 10 bash -c "until rosparam list >/dev/null 2>&1; do sleep .25; done"
python3 -B /light/check.py 60 &
python3 -B /light/node.py &
python3 -B /light/shadow_4b.py &
python3 -B /light/plan_view.py &
python3 -B /light/health.py &
timeout 35 python3 -B /light/test_ros.py' 
