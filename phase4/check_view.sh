#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
docker run --rm -i --network none --init --read-only --tmpfs /tmp:rw,size=128m,mode=1777 --tmpfs /exchange:rw,mode=1777 --cap-drop ALL --cpus 2 --memory 1500m --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -v "$PWD:/ws:ro" -w /ws vins-noetic-arm64:v3 bash -es <<'CHECK'
source /ws/devel/setup.bash
mkdir -p /tmp/.ros/log
roscore >/tmp/master 2>&1 &
roscore -p 11312 >/tmp/master2 2>&1 &
for i in {1..15}; do if rosparam list >/dev/null 2>&1; then break; fi; sleep .2; done
ROS_MASTER_URI=http://127.0.0.1:11312 python3 -Bu plan_worker.py >/tmp/worker 2>&1 &
python3 -Bu plan_view.py >/tmp/view 2>&1 &
trap 'tail -5 /tmp/worker; cut -c1-90 /tmp/view | tail -10' EXIT
rosrun topic_tools relay /fixture/body /experiment/planner/odom __name:=phase4_odom_relay &
rosrun topic_tools relay /fixture/target /target_ekf_odom __name:=phase4_target_adapter &
timeout 24 python3 -B - <<'PY'
from plan_view import *
rospy.init_node('phase3_shadow')
pubs=[rospy.Publisher(t,c,queue_size=1) for t,c in [('/fixture/body',Odometry),('/fixture/target',Odometry),('/px4/armed',Bool),('/phase3/view/status',String)]]
seen=[]
sub=rospy.Subscriber('/phase4/view/trajectory',MarkerArray,lambda m: seen.append(m))
for ok in (True,False):
    seen.clear();start=time.time()
    while time.time()-start<(15 if ok else 1):
        b=Odometry();t=Odometry()
        for x in (b,t):
            x.header.stamp=rospy.Time.now();x.header.frame_id='world';x.pose.pose.orientation.w=1
        t.pose.pose.position.x=1.25
        for pub,m in zip(pubs,[b,t,Bool(False),String(json.dumps(dict(state='TRACKING' if ok else 'CANCELLED',health='READY',authorized=ok,valid=ok)))]):pub.publish(m)
        time.sleep(.04)
        if ok and seen and len(seen[-1].markers[0].points)>2:break
    assert seen and all(m.action==(Marker.ADD if ok else Marker.DELETE) for m in seen[-1].markers)
    print('PASS',ok,len(seen[-1].markers[0].points))
PY
CHECK
