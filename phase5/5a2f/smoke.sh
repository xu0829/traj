#!/bin/bash
set -eu
cd "$(dirname "$0")"
docker run --rm --network none --cpuset-cpus=0-5 --cpus 2 --memory 1500m --init --read-only --tmpfs /tmp:rw,size=128m,mode=1777 --tmpfs /exchange:rw,mode=1777 --tmpfs /out:rw,mode=1777 --cap-drop ALL --security-opt no-new-privileges --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -v "$HOME/faster_tracker/phase4:/ws:ro" -v "$PWD:/diag:ro" -w /ws --entrypoint bash vins-noetic-arm64:v3 -ec '
source /ws/devel/setup.bash; export PYTHONPATH=/ws:$PYTHONPATH
roscore >/tmp/master 2>&1 &
python3 -Bu /diag/guard.py >/out/guard.log 2>&1 &
python3 -Bu /diag/plan_worker.py >/out/worker.log 2>&1 &
export ISOLATED_FIXTURE=yes
for role in body target state;do python3 -Bu /diag/feed.py $role /experiment/planner/odom:=/fixture/body /target_ekf_odom:=/fixture/tag >/tmp/$role 2>&1 & done
python3 -Bu /diag/plan_view.py --fox /experiment/planner/odom:=/fixture/body /target_ekf_odom:=/fixture/tag >/out/view 2>&1 &
rc=0; timeout 32 python3 -Bu /diag/smoke.py || rc=$?
grep -E "^START|^EXIT|^RESET|^ACK|^HOLD|^WAIT_NEW|Error|Traceback" /out/worker.log | cut -c1-145 |tail -25; tail -4 /out/guard.log; if ((rc));then tail -n 4 /tmp/body /tmp/state /tmp/target /out/view; tail -15 /out/worker.log;fi; exit $rc'
