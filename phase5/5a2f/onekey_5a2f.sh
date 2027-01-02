#!/usr/bin/env bash
# 4B ground shadow only. Planner and traj_server run on a separate, network-disabled master.
set -euo pipefail
diagdir=$(cd "$(dirname "$0")" && pwd)
if [[ ${1:-start} == replay && -n ${2:-} ]]; then set -- replay "$(realpath "$2")"; fi
cd "$diagdir/../../phase4"
if [[ ${1:-start} == replay ]]; then exec python3 -B "$diagdir/replay.py" "${2:-$diagdir/../runs/rec90_20261228_093851_owW8}"; fi
if [[ ${1:-start} != stop ]]; then sha256sum --quiet -c "$diagdir/phase4.sha256" || { echo '板端基线不同，请核对版本'; exit 1; }; fi
base=$(cd .. && pwd)
if [[ ${1:-start} != stop ]]; then
  (cd "$diagdir" && sha256sum --quiet -c SHA256SUMS)
  (cd "$base" && sha256sum --quiet -c "$diagdir/base.sha256")
fi
exec 9>.onekey_4b.lock
flock -n 9 || { echo '另一条管理命令正在执行'; exit 1; }
image=vins-noetic-arm64:v3
names=(faster_tracker_4b_odom faster_tracker_tag faster_tracker_2b faster_tracker_2a faster_tracker_3d faster_tracker_4b_target faster_tracker_4b_plan faster_tracker_4b_view)
exchange=/dev/shm/xu_5a2f_plan_$(id -u)
common=(--rm --network host --read-only --tmpfs /tmp:rw,size=64m,mode=1777 --cap-drop ALL --security-opt no-new-privileges --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -e OPENBLAS_NUM_THREADS=1 --entrypoint bash)
probe(){
  docker run --cpuset-cpus=0-5 -i "${common[@]}" "$image" -c 'mkdir -p /tmp/.ros/log; source /opt/ros/noetic/setup.bash; exec timeout -k 2 15 python3 -u - "$1"' _ "$1" <<'PY'
import sys,time,json,rospy,rosnode
from std_msgs.msg import Bool,String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from tf2_msgs.msg import TFMessage
pre=sys.argv[1]=='pre'
rospy.init_node('shadow_4b_check',anonymous=True)
if rospy.get_param('/use_sim_time',False):sys.exit('拒绝模拟时钟')
if pre:
    publishers, subscribers, _ = rospy.get_master().getSystemState()[2]
    for topic,nodes in publishers+subscribers:
        if topic=='/target_ekf_odom' and any(rosnode.rosnode_ping(n,max_count=1,verbose=False) for n in nodes):
            sys.exit('已有目标发布或消费节点，拒绝接入: '+str(nodes))
    busy=set(rosnode.get_node_names()) & {'/qr_target','/tag_2a_check','/tag_2b_estimator','/phase3_shadow','/phase4_odom_relay','/phase4_target_adapter'}
    busy={n for n in busy if rosnode.rosnode_ping(n,max_count=1,verbose=False)}
    if busy:sys.exit('存在同名 ROS 节点，未覆盖: '+str(busy))
adapter={};seen={}; sub=[]; state={}; ekf='-'
def record(k,m):
    global state,ekf
    if k=='TF':
        for f in m.transforms:
            if f.header.frame_id=='world' and f.child_frame_id in ('map','body'):
                seen[f.child_frame_id]=f.header.stamp.to_sec()
        return
    if k=='未解锁' and m.data:
        seen['armed']=True;return
    if k=='4B':adapter.update(json.loads(m.data))
    if k=='3D':state=json.loads(m.data)
    if k=='EKF':ekf=m.data
    if k in ('VINS','odom') and m.header.frame_id!='world':return
    seen[k]=m.header.stamp.to_sec() if k in ('VINS','odom') else time.time()
topics={'未解锁':('/px4/armed',Bool),'VINS':('/vins_estimator/odometry',Odometry),'TF':('/tf',TFMessage)}
if not pre:topics.update({'4B':('/phase4/adapter_status',String),'odom':('/experiment/planner/odom',Odometry),'Tag图像':('/qr_target/image',Image),'2A':('/target/status',String),'EKF':('/target/ekf/status',String),'3D':('/phase3/view/status',String)})
for k,(t,c) in topics.items():sub.append(rospy.Subscriber(t,c,lambda m,key=k:record(key,m),queue_size=2,buff_size=4194304))
end=time.monotonic()+9
while True:
    time.sleep(.1)
    if seen.get('armed'):sys.exit('飞控已解锁，拒绝地面测试')
    now=time.time()
    missing=[k for k in (set(topics)-{'TF'})|{'body','map'} if not 0<=now-seen.get(k,0)<(2.5 if k=='未解锁' else 1.8 if k in ('2A','Tag图像') else .3)]
    if not pre and state.get('health')!='READY':missing.append(state.get('health','等待3D'))
    if not missing:break
    if time.monotonic()>end:sys.exit('数据缺失或不新鲜: '+', '.join(missing))
print('VINS / world→body / world→map 正常，飞控未解锁')
if not pre:print('odom、Tag图像、2A、2B、3D 在线 | EKF:',ekf,'| 3D:',state['health'],state['state'],'| 授权:',state['authorized'],'| 4B 已发布帧数:',adapter['published'])
PY
}
owned(){ docker ps -aq --filter label=xu.phase4=shadow --filter label=xu.5a2f=light --filter "name=^/$1$"; }
stop_all(){
  for ((i=${#names[@]}-1;i>=0;i--)); do
    id=$(owned "${names[i]}")
    if [[ -n $id ]]; then docker stop -t 6 "$id" >/dev/null; fi
  done
  if [[ -d $exchange && -O $exchange && ! -L $exchange ]]; then
    rm -f "$exchange"/{input,result,candidate,barrier}{,.tmp}
    rmdir "$exchange" || :
  fi
  echo '本脚本管理的影子容器已停止。'
}
inspect_stack(){
  count=0
  docker info >/dev/null
  for n in "${names[@]}"; do
    if docker inspect --type container "$n" >/dev/null 2>&1; then
      [[ -n $(owned "$n") ]] || { echo "同名外部容器 $n，未修改"; return 1; }
      docker inspect -f '{{.Name}} {{.State.Status}} {{.State.StartedAt}}' "$n"
      count=$((count+1))
    fi
  done
}
status(){
  inspect_stack
  if ((count!=${#names[@]})); then echo "已运行组件不完整 ($count/${#names[@]})"; return 1; fi
  local logdir
  logdir=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/out"}}{{.Source}}{{end}}{{end}}' faster_tracker_2b)
  probe live || { echo '请检查上游；若 ROS 已重启，执行 restart'; return 1; }
  docker inspect -f '{{.HostConfig.NetworkMode}}' faster_tracker_4b_plan | grep -qx none
  local planlog="${logdir%/*}/phase4/plan.jsonl"
  if [[ -r $planlog ]]; then
    awk '/"state":/{state=$0} /"hover": false/{n++} END{print "规划显示最近状态:",state,"累计曲线:",n+0}' "$planlog"
  fi
  if [[ -r $logdir/ekf.csv ]]; then
    awk -F, '$3=="init"||$3=="update" {ok++} $3=="invalid_or_stale" {bad++} END{printf "本次累计：EKF 接收 %d 帧，无效或超时 %d 帧（在线不代表稳定锁定）\n",ok,bad}' "$logdir/ekf.csv"
  fi
}
launch(){
  local index=$1 dir=$2 cpu=$3 cmd=$4
  local mounts=()
  if [[ $index == 7 ]]; then mounts=(-v "$exchange:/exchange" -v "$diagdir:/diag:ro"); fi
  if [[ $dir == phase2 || $dir == phase2b ]]; then
    mounts=(-v "$diagdir:/light:ro" -e PYTHONPATH=/app)
  fi
  if [[ $dir == phase3d && ${FOX:-0} == 1 ]]; then
    mounts=(-v "$PWD/shadow_4b.py:/tmp4b/shadow_4b.py:ro" -e PYTHONPATH=/app)
  elif [[ $dir == phase3d ]]; then
    mounts=(-v "$diagdir:/tmp4b:ro" -e PYTHONPATH=/app)
  fi
  mkdir -p "$out/$dir"
  docker run --cpuset-cpus=0-5 -d "${common[@]}" --init "${mounts[@]}" --label xu.phase4=shadow --label xu.5a2f=light --name "${names[index]}" --cpus="$cpu" --cpu-shares=128 --log-opt max-size=5m --log-opt max-file=2 -v "$base/$dir:/app:ro" -v "$out/$dir:/out" -w /app "$image" -c 'mkdir -p /tmp/.ros/log; source /opt/ros/noetic/setup.bash; exec timeout -s INT -k 5 600 bash -ec "$1"' _ "$cmd" >/dev/null
}
case ${1:-start} in
  stop) inspect_stack; stop_all; exit;;
  status) status; exit;;
  restart) inspect_stack; stop_all;;
  start) ;;
  *) echo '用法: bash onekey_5a2f.sh [start|status|stop|restart|replay]'; exit 2;;
esac
inspect_stack
if ((count)); then echo '已有会话，不重复启动、不延长计时。'; status; exit; fi
echo "a13f645db48b788e6dc4b5ba6ad5afb107a7e5da58a893f291cc7001446fdc74  $base/phase3d/shadow.py" | sha256sum -c - || { echo '3D 版本已变化，请核对 4B 遥测扩展'; exit 1; }
probe pre
mkdir -p runs
out=$(mktemp -d "$PWD/runs/4b_$(date +%Y%m%d_%H%M%S)_XXXX")
echo "5A-2F/G 地面诊断版记录: $out"
rollback(){
  for n in "${names[@]}"; do docker logs --tail 4 "$n" 2>&1 || :; done
  stop_all
}
trap rollback EXIT
trap 'exit 130' INT TERM
launch 0 phase4 .5 'exec rosrun topic_tools relay /vins_estimator/odometry /experiment/planner/odom __name:=phase4_odom_relay'
launch 1 phase1 0 'exec nice -n 10 python3 -Bu -c "import cv2; cv2.setNumThreads(1); import qr_target_node as q; print(cv2.getNumThreads()); q.main()" _tag_id:=0'
launch 2 phase2b .5 'exec python3 -Bu /light/node.py'
launch 3 phase2 1 'exec python3 -Bu /light/check.py 600'
launch 4 phase3d .6 'python3 -B -m unittest test_live; exec python3 -Bu /tmp4b/shadow_4b.py'
launch 5 phase4 .5 'exec python3 -Bu target_odom.py > /out/target_world.csv'
mkdir -m 700 -p "$exchange"
[[ -O $exchange && ! -L $exchange ]]
rm -f "$exchange"/{input,result,candidate,barrier}{,.tmp}
docker run --cpuset-cpus=0-5 -d --rm --init --network none --name "${names[6]}" --label xu.phase4=shadow --label xu.5a2f=light \
  --read-only --tmpfs /tmp:rw,size=128m,mode=1777 --cap-drop ALL --security-opt no-new-privileges \
  --cpus 2 --cpu-shares 128 --memory 1500m --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -v "$PWD:/ws:ro" \
  -v "$exchange:/exchange" -v "$diagdir:/diag:ro" -v "$out/phase4:/out" -w /ws "$image" bash -ec '
  source /ws/devel/setup.bash
  export PYTHONPATH=/ws:${PYTHONPATH:-}
  mkdir -p /tmp/.ros/log
  roscore >/tmp/master 2>&1 &
  python3 -Bu /diag/guard.py >/out/guard.log 2>&1 &
  timeout -s INT -k 5 600 python3 -Bu /diag/plan_worker.py >/out/worker.log 2>&1 &
  wait -n; exit 1' >/dev/null
viewarg=''
if [[ ${FOX:-0} == 1 ]]; then viewarg=--fox; fi
launch 7 phase4 .5 "exec python3 -Bu /diag/plan_view.py $viewarg > /out/plan.jsonl"
for i in {1..40}; do
  if grep -qs 'READY isolated' "$out/phase4/worker.log"; then break; fi
  sleep .25
done
grep 'READY isolated' "$out/phase4/worker.log"
grep 'READY guard' "$out/phase4/guard.log"
status
trap - EXIT INT TERM
echo '影子数据链已启动，限时约10分钟。等待手动 r 和新鲜授权目标后隔离规划；仅地面影子计算，不接飞控。'
