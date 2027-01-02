#!/usr/bin/env bash
set -euo pipefail
base=$HOME/faster_tracker
cd "$base/phase5/runs"
exec 9>../.record90.lock
flock -n 9 || { echo '已有录制任务'; exit 1; }
bash "$base/phase5/5a2f/onekey_5a2f.sh" status
id=$(docker inspect -f '{{.Id}}' faster_tracker_4b_plan)
[[ $(docker inspect -f '{{.HostConfig.NetworkMode}}' "$id") == none ]] || exit 1
out=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/out"}}{{.Source}}{{end}}{{end}}' "$id")
[[ $out == "$base"/phase4/runs/*/phase4 && -w $out ]] || exit 1
start=$(docker inspect -f '{{.State.StartedAt}}' "$id")
(( $(date +%s) - $(date -d "$start" +%s) < 480 )) || { echo '4B 剩余时间不足，请在未授权时重开 4B'; exit 1; }
d=$(mktemp -d "$PWD/rec90_$(date +%Y%m%d_%H%M%S)_XXXX")
n=${d##*/}
echo "录制目录 $d"
run=${out%/*}
mkdir "$d/diag"
tools=$base/phase5
[[ -r $tools/cpu90.py && -r $tools/5a2f/report90.py ]] || { echo '缺少诊断脚本'; exit 1; }
python3 -B "$tools/cpu90.py" "$d" &
monitor=$!
trap 'touch "$d/.done"; rm -f "$out/.timing"' EXIT
touch "$out/.timing"
printf '%s %s %s\n' "$(date +%s.%N)" "$run" "$id" > "$d/diag/session.txt"
rec='exec timeout -s INT -k 8 90 /opt/ros/noetic/lib/rosbag/record --buffsize=16 --chunksize=64 -O'
docker exec "$id" bash -ec "source /ws/devel/setup.bash; $rec /out/$n.bag /experiment/planner/position_cmd /experiment/planner/odom /experiment/planner/trajectory /experiment/planner/heartbeat /target_ekf_odom /rosout_agg" >"$d/plan.log" 2>&1 & p=$!
docker run --cpuset-cpus=0-5 --rm --network host --read-only --tmpfs /tmp:rw,size=64m,mode=1777 --cap-drop ALL --security-opt=no-new-privileges --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 -v "$d:/out" --entrypoint bash vins-noetic-arm64:v3 -ec "source /opt/ros/noetic/setup.bash; $rec /out/live.bag /imu /vins_estimator/odometry /phase3/view/status /px4/armed /target/ekf/status /qr_target/pose /target/map_pose /target/status /target/ekf/filtered /target/ekf/predicted /target/ekf/velocity /phase4/adapter_status /phase4/mission_snapshot /target_ekf_odom /experiment/planner/odom" >"$d/live.log" 2>&1 & l=$!
for _ in {1..15}; do
 if [[ -f $d/live.bag.active && -f $out/$n.bag.active ]]; then echo '双路录制已开始，静止10秒后在另一终端执行 r，第40秒左右遮挡一次约1秒，再移开并缓慢移动 Tag，约第70秒执行 c。'; break; fi
 sleep 1
done
a=0;b=0;wait "$p" || a=$?; wait "$l" || b=$?
touch "$d/.done"
rm -f "$out/.timing"
wait "$monitor" || echo '警告：负载采集失败'
printf '%s plan=%s live=%s\n' "$(date +%s.%N)" "$a" "$b" >> "$d/diag/session.txt"
# Snapshot the same 4B session, including the lead-in before the 90 s bags.
for file in "$out"/{worker.log,guard.log,plan.jsonl,target_world.csv,exchange_view.jsonl,exchange_worker.jsonl} "$run"/phase2b/ekf.csv "$run"/phase2/observations.csv; do
  if [[ -s $file ]]; then head -c "$(stat -c %s "$file")" "$file" > "$d/diag/${file##*/}"
  else echo "缺少日志：$file" | tee -a "$d/diag/warnings.txt"; fi
done
partial=0
if [[ -s $out/$n.bag ]]; then cp "$out/$n.bag" "$d/5a2.bag"; fi
if [[ -s $out/$n.bag.active ]]; then cp "$out/$n.bag.active" "$d/5a2.bag.active"; fi
if [[ $a != 124 || $b != 124 || ! -s $d/5a2.bag || ! -s $d/live.bag ]]; then
  partial=1
  echo "录制不完整 plan=$a live=$b，保留现场，不可验收" | tee -a "$d/diag/warnings.txt"
fi
if ! docker run --cpuset-cpus=0-5 --rm --network none --read-only --tmpfs /tmp:rw,size=64m,mode=1777 \
  --cap-drop ALL --security-opt=no-new-privileges --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONUTF8=1 \
  -v "$d:/data:ro" -v "$d/diag:/data/diag:rw" -v "$tools/5a2f/report90.py:/report90.py:ro" \
  --entrypoint bash vins-noetic-arm64:v3 -ec 'source /opt/ros/noetic/setup.bash; python3 -B /report90.py /data'
then partial=1; echo '数据不全或无法校验，请保留压缩包排查。' | tee -a "$d/diag/warnings.txt"; fi
if ((partial)); then echo INCOMPLETE > "$d/diag/INCOMPLETE"; fi
tar -czf "$d.tar.gz.tmp" -C "$d" .
tar -tzf "$d.tar.gz.tmp" >/dev/null
mv "$d.tar.gz.tmp" "$d.tar.gz"
echo "已打包 $d.tar.gz"
echo "在电脑终端下载：scp orangepi@192.168.2.110:$d.tar.gz ."

if ((partial)); then echo 不完整诊断包，不能用于验收; exit 1; fi
