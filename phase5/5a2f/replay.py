"""Offline validation of the original decision, never starts ROS or Docker."""
from pathlib import Path
from unittest.mock import patch
import sys,json,collections
from plan_io import active

def replay(path):
    diag=Path(path)/'diag'
    timeline=[json.loads(x) for x in (diag/'timeline.jsonl').read_text().splitlines()]
    start=next(e['at'] for e in timeline if e['event']=='counts' and e['bag']=='live')
    resets=[e['at'] for e in timeline if e['event']=='reset']
    world=[(x['stamp_ns']/1e9+x['age_ms']['world']/1000,x['stamp_ns']/1e9)
           for x in timeline if x['event']=='frame' and 'world' in x['age_ms']]
    counts=collections.Counter(); matched=newer=0
    for line in (diag/'worker.log').read_text().splitlines():
        if not line.startswith('RESET '):continue
        r=json.loads(line.split(' ',3)[3]); at=r['at']
        if not any(abs(at-t)<0.00001 for t in resets):continue
        counts[r['reason']]+=1
        if r['reason']!='target_stale':continue
        d=r['input']; stamp=d['target'][0]; result={}
        with patch('plan_io.time.time',return_value=at):active(d,result)
        matched+=result.get('reason')=='target_stale'
        seen=any(d['at']<rx<=at and ts>stamp+1e-6 for rx,ts in world)
        newer+=seen
        print(f'{at-start:.3f}s 目标年龄 {(at-stamp)*1000:.2f}ms，快照到判断 {(at-d["at"])*1000:.2f}ms，期间录到更新目标：{seen}')
    print('时间线内重置：',dict(counts),'按原阈值复现目标超时：',matched,'期间录到更新目标：',newer)
    if sum(counts.values())!=len(resets) or not resets:raise SystemExit('重置记录缺失或无法匹配，请检查原包')
    print('录包到达时间不等于实际回调、写入或读取时间。未运行 ROS。')

if __name__=='__main__':replay(sys.argv[1])
