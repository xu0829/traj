"""Read two sealed bags offline, never initialize ROS or publish."""
import json,sys,statistics
from pathlib import Path
from bisect import bisect_right
from collections import Counter

def usage(a,b):
    x,y=([int(v) for v in s.split()[1:9]] for s in (a,b))
    total=sum(y)-sum(x)
    if total>0:return round(100*(1-(sum(y[3:5])-sum(x[3:5]))/total),1)

def match(lo,hi,tr,cmd,hb):
    # Require new non-hover trajectory, current time span, matching READY and fresh heartbeat.
    candidates={}
    for t,s,i,hover,dur in tr:
        if lo<=t<hi and s>=lo and not hover:candidates.setdefault(i,[]).append((t,s,s+dur))
    for t,s,i,flag in cmd:
        if not (lo<=t<hi and flag==1 and lo<=s<hi):continue
        j=bisect_right(hb,t)-1
        if j<0 or hb[j]<lo or t-hb[j]>.5:continue
        if any(r<=t and start<=s<=end for r,start,end in candidates.get(i,())):return t

def main(root):
    import rosbag
    diag=root/'diag'
    rows=[];out=[]
    def event(t,kind,**kw):rows.append(dict(at=t,event=kind,**kw))
    states=[];tr=[];cmd=[];hb=[];armed=[];missing=[]
    stages={'/qr_target/pose':'tag','/target/map_pose':'map','/target/ekf/filtered':'ekf','/target_ekf_odom':'world'}
    frames={};prev=None;offsets=[]
    for bag in ['live','5a2']:
        if bag=='5a2' and not (root/'5a2.bag').is_file():
            missing.append('5a2.bag')
            out.append('隔离包缺失，规划连续性、取消及恢复不可验收。')
            continue
        with rosbag.Bag(str(root/(bag+'.bag'))) as b:
            counts={k:v.message_count for k,v in b.get_type_and_topic_info().topics.items()}
            required=('/imu /vins_estimator/odometry /px4/armed /phase3/view/status /qr_target/pose /target/map_pose /target/ekf/filtered /target/ekf/velocity /target/ekf/status /target_ekf_odom /experiment/planner/odom' if bag=='live' else '/target_ekf_odom /experiment/planner/position_cmd /experiment/planner/trajectory /experiment/planner/heartbeat /experiment/planner/odom')
            missing.extend(bag+':'+k for k in required.split() if not counts.get(k))
            if not any(counts.values()):
                if bag=='live':raise ValueError('live.bag 为空，无法确定追踪时间')
                event(t0,'counts',bag=bag,counts=counts)
                out.append('隔离包为空，规划指令和恢复无法验证。')
                continue
            event(b.get_start_time(),'counts',bag=bag,counts=counts)
            if bag=='live':t0=b.get_start_time();end=b.get_end_time()
            # Live status defines authorization even after the last planner message.
            for k,m,ts in b.read_messages(topics=required.split()):
                t=ts.to_sec()
                if k=='/imu':offsets.append((m.header.stamp-ts).to_sec()*1000)
                if k in stages:
                    key=stages[k] if bag=='live' else 'isolated'
                    frames.setdefault(m.header.stamp.to_nsec(),{}).setdefault(key,t)
                elif k=='/phase3/view/status':
                    d=json.loads(m.data);state=d['state'];ok=state=='TRACKING' and d['authorized'] and d['valid'] and d['health']=='READY'
                    if (state,ok)!=prev:
                        states.append((t,state,ok));prev=(state,ok);event(t,'state',state=state,valid=ok,health=d['health'])
                elif k=='/px4/armed':armed.append(m.data)
                elif k.endswith('/trajectory'):tr.append((t,m.start_time.to_sec(),m.traj_id,m.hover,sum(m.duration)))
                elif k.endswith('/position_cmd'):cmd.append((t,m.header.stamp.to_sec(),m.trajectory_id,m.trajectory_flag))
                elif k.endswith('/heartbeat'):hb.append(t)
    def describe(label,values):
        if values:
            out.append('%s：%d 帧，提前 %d，最大提前 %.3f ms，超前>10ms %d，滞后≥300ms %d' % (label,len(values),sum(x>0 for x in values),max(0,max(values)),sum(x>10 for x in values),sum(x<=-300 for x in values)))
    describe('IMU 对录包接收',offsets)
    samples={};faults=Counter();tracefile=diag/'exchange_view.jsonl'
    if tracefile.exists():
        for line in tracefile.read_text(errors='replace').splitlines():
            try:row=json.loads(line)
            except ValueError:continue
            if row[0]!='imu_sample':continue
            _,seq,rx,stamp,reason=row
            if rx and stamp and t0<=rx<=end:samples[rx]=(stamp-rx)*1000
            if str(reason).startswith('imu_'):faults[reason]+=1
    describe('IMU 对回调接收（快照去重）',list(samples.values()))
    if faults:out.append('IMU 拒绝快照 '+str(dict(faults)))
    spans=[(a[0],b[0]) for a,b in zip(states,states[1:]+[(end,'',False)]) if a[2] and a[0]<b[0]]
    def tracked(t):return any(l<=t<r for l,r in spans)
    ages={k:[] for k in ['tag','map','ekf','world','isolated']}
    for ns,arr in frames.items():
        stamp=ns/1e9;ms={k:round(1000*(t-stamp),2) for k,t in arr.items()}
        event(stamp,'frame',stamp_ns=ns,age_ms=ms)
        for k,v in ms.items():
            if tracked(arr[k]):ages[k].append(v)
    def stats(v):return ('%d/%d ms'%(statistics.median(v),sorted(v)[int(.95*(len(v)-1))])) if v else '无样本'
    out.append('目标年龄（中位/95分位，按首次录到的观测帧）：'+ ' → '.join(k+' '+stats(v) for k,v in ages.items()))
    paired=[(a['ekf']-a['map'])*1000 for a in frames.values() if 'map' in a and 'ekf' in a and tracked(a['ekf'])]
    out.append('同帧地图观测到 EKF 录入的时间差：'+stats(paired)+'；各阶段样本不同，不能直接相减。')
    for x,y in zip(cmd,cmd[1:]):
        if y[0]-x[0]>.10:event(x[0],'raw_gap_all',duration_s=y[0]-x[0])
    if len(cmd)>1:out.append('原始指令最长相邻间隔（含跨授权段）%.3fs。'%max(y[0]-x[0] for x,y in zip(cmd,cmd[1:])))
    decisions=[]
    if (diag/'guard.log').exists():
        for line in (diag/'guard.log').read_text().splitlines():
            if not line.startswith('{'):continue
            try:g=json.loads(line)
            except ValueError:continue
            if t0<=g['at']<=end:decisions.append(g)
    if not decisions:out.append('无保护判定样本，不可验收。')
    else:
        passed=[g['at'] for g in decisions if not g['reason']]
        out.append('影子保护通过采样 %d，按实时包时间比对非授权段通过 %d（需核对跨容器时延）。'%(len(passed),sum(not tracked(t) for t in passed)))
        for t,state,ok in states:
            if state!='CANCELLED':continue
            stop=next((a for a,b,c in states if a>t and c),end)
            blocked=next((g['at'] for g in decisions if t<=g['at']<stop and g['reason']=='CANCELLED'),None)
            if blocked is not None:
                out.append('录包取消到保护识别 %.1fms，识别后至再授权通过 %d。'%((blocked-t)*1000,sum(blocked<=a<stop for a in passed)))
            else:out.append('未找到录包取消之后的取消判定边沿，请对齐 guard.log。')
            out.append('取消至再授权：通过采样 %d，取消前半秒通过 %d。'%(sum(t<=a<stop for a in passed),sum(t-.5<=a<t for a in passed)))
    if (diag/'worker.log').exists():
        counts=Counter()
        for line in (diag/'worker.log').read_text(errors='replace').splitlines():
            if line.startswith("Traceback"):counts["traceback"]+=1
            if line.startswith("KeyboardInterrupt"):counts["interrupt"]+=1
            if line.startswith("RuntimeError:"):
                out.append("进程异常："+line[:180]);missing.append("worker_error")
            f=line.split()
            if len(f)>2 and f[0]=='FAULT_LOCK' and t0<=float(f[1])<=end:missing.append('FAULT_LOCK')
            if len(f)>2 and f[0] in ('START','EXIT','HOLD','WAIT_NEW','ACK','CLEANUP','FAULT_LOCK') and t0<=float(f[1])<=end:
                counts[f[0]]+=1;event(float(f[1]),f[0],pid=f[2])
        if counts["traceback"]>counts["interrupt"] and "worker_error" not in missing:
            missing.append("unexpected_traceback")
        out.append('规划进程及恢复事件 '+str(dict(counts)))
    task_changes=Counter();resets=[];bad=0;log=diag/'worker.log'
    if log.exists():
        for line in log.read_text(errors='replace').splitlines():
            if not line.startswith('RESET '):continue
            try:
                d=json.loads(line.split(' ',3)[3]);t=d['at'];reason=d['reason']
                if t0<=t<=end:
                    if reason=='task_changed':
                        task_changes[(d.get('input') or {}).get('blocked') or 'unknown']+=1
                    resets.append((t,reason));event(t,'reset',reason=reason,tracking=tracked(t),pid=d['pid'],target_age_s=d.get('target_age_s'))
            except (ValueError,IndexError,KeyError):bad+=1
    if not log.exists() or not log.stat().st_size or bad:out.append('注意：重置日志缺失或不完整。')
    if not spans:out.append('未观察到有效追踪，无法判断连续性。')
    out.append('全程任务变更重置（task_changed，按重置时输入状态）：'+str(dict(task_changes)))
    active_resets=Counter(r for t,r in resets if tracked(t))
    out.append('有效追踪期 RESET %d 次，其中目标超时 %d 次、空输入 %d 次；全程 RESET %d 次。'%(sum(active_resets.values()),active_resets['target_stale'],active_resets['input_empty'],len(resets)))
    for lo,hi in spans:
        reasons=Counter(r for t,r in resets if lo<=t<hi)
        times=[t for t,*_ in cmd if lo<=t<hi];gaps=[(x,y) for x,y in zip(times,times[1:]) if y-x>.1]
        for x,y in gaps:event(x,'cmd_gap',duration_s=y-x)
        text='无指令' if not times else '首发等待 %.2fs，段内间隔>100ms %d次，末尾无指令 %.2fs'%(times[0]-lo,len(gaps),hi-times[-1])
        event(lo,'span',until=hi,reasons=reasons,commands=len(times),gaps=len(gaps))
        if hi-lo>=1 or times:out.append('有效追踪 %.2f–%.2fs：RESET %d次 %s；%s。'%(lo-t0,hi-t0,sum(reasons.values()),dict(reasons) if reasons else '',text))
    lost=False
    for i,(t,state,ok) in enumerate(states):
        if state!='TARGET_LOST':continue
        lost=True
        next_state=next(((a,b,c) for a,b,c in states[i+1:] if c or b in ('CANCELLED','INVALIDATED','WAIT_MANUAL','IDLE','STABILIZING','COMPLETED')),None)
        if not next_state or not next_state[2]:out.append('%.2fs 丢失：本任务未观察到重新授权。'%(t-t0));continue
        re=next_state[0];stop=next((u for u,s,k in states if u>re and s!='TRACKING'),end)
        result=None
        for lo,hi in spans:
            if re<=lo<stop:
                result=match(lo,min(hi,stop),tr,cmd,hb)
                if result is not None:break
        event(t,'recovery',reauthorized=re,new_cmd=result,until=stop)
        out.append('%.2fs 丢失，%.2fs 恢复授权；'%(t-t0,re-t0)+('%.2fs 后出现新非悬停轨迹对应指令。'%(result-re) if result else '直到退出追踪或录制结束，未证实新非悬停指令恢复。'))
    if not lost:out.append('没有 TARGET_LOST，未覆盖丢失恢复。')
    for i,(t,state,ok) in enumerate(states):
        if state!='CANCELLED' or not cmd:continue
        until=next((a for a,_,valid in states[i+1:] if valid),end)
        tail=[a for a,*_ in cmd if t<=a<until]
        out.append('取消后至下次授权或录制结束，隔离端收到原始指令 %d 条%s。'%(len(tail),'，最晚 %.1f ms'%((tail[-1]-t)*1000) if tail else '（未观察到不等于保护已验证）'))
    segments={'有效追踪':[], '采样发现规划进程':[], '取消后未再授权':[]}
    load=diag/'load.jsonl';prev=None;cpu=[];throttled=Counter();names=set();seen=set();per_cpu={}
    if load.exists():
        for line in load.read_text().splitlines():
            try:q=json.loads(line)
            except ValueError:continue
            if prev and 'stat' in q and 'stat' in prev:
                dt=q['elapsed']-prev['elapsed'];u=usage(prev['stat'],q['stat']);sample={}
                if u is not None:cpu.append(u)
                for k,(us,n) in q.get('containers',{}).items():
                    if k not in prev.get('containers',{}) or dt<=0:continue
                    a,b=prev['containers'][k];names.add(k);sample[k]=dict(one_core_pct=round((us-a)/dt/10000,1),throttled_periods=n-b)
                    per_cpu.setdefault(k,[]).append(sample[k]['one_core_pct'])
                    if n>b:throttled[k]+=n-b
                for pid in q.get('launch_pids',[]):
                    if pid not in seen:event(q['at'],'launch_seen',pid=pid,tracking=tracked(q['at']));seen.add(pid)
                if u is not None:
                    t=q['at']
                    if tracked(t):segments['有效追踪'].append((u,sample))
                    if q.get('launch_pids'):segments['采样发现规划进程'].append((u,sample))
                    if t<=end and next((state for a,state,valid in reversed(states) if a<=t and (valid or state=='CANCELLED')),None)=='CANCELLED':segments['取消后未再授权'].append((u,sample))
                event(q['at'],'cpu',host_pct=u,containers=sample)
            prev=q
    if cpu:out.append('负载采样全程（%d 个间隔）整机 CPU 平均 %.1f%%，半秒采样峰值 %.1f%%。'%(len(cpu),statistics.mean(cpu),max(cpu)))
    else:out.append('缺少整机 CPU 样本。')
    out.append('容器触发 CPU 限额的周期数：'+(str(dict(throttled)) if throttled else '未观察到') if names else '无容器 CPU 样本。')
    if names:out.append('全程已采样容器平均 CPU（100% 为一核）：'+'，'.join(k.replace('faster_tracker_','')+' %.1f%%'%statistics.mean(v) for k,v in sorted(per_cpu.items())))
    if names:out.append('采样看到 %d 个不同的规划启动进程（可能漏掉短进程，RESET 不等于重启成功）。'%len(seen))
    for label,group in segments.items():
        if not group:continue
        values=[x for x,_ in group]
        parts=[]
        for name in sorted(names):
            v=[sample[name]['one_core_pct'] for _,sample in group if name in sample]
            if v:parts.append(name.replace('faster_tracker_','')+' %.1f%%'%statistics.mean(v))
        out.append('%s（%d 个间隔）整机 %.1f%%，峰值 %.1f%%；容器：%s'%(label,len(group),statistics.mean(values),max(values),'，'.join(parts)))
    if any(armed):out.insert(0,'注意：录到已解锁状态。')
    if missing:out.insert(0,'缺失或异常：'+', '.join(missing))
    (diag/'counts.txt').write_text(''.join(json.dumps(x)+'\n' for x in rows if x['event']=='counts'))
    with (diag/'timeline.jsonl').open('w') as f:
        for row in sorted(rows,key=lambda x:x['at']):
            row['relative_s']=round(row['at']-t0,5);print(json.dumps(row,ensure_ascii=False),file=f)
    text='\n'.join(out);(diag/'summary.txt').write_text(text+'\n');print(text)
    return bool(missing)
if __name__=='__main__':sys.exit(main(Path(sys.argv[1])))
