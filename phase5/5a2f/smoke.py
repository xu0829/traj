import time,json
from plan_io import write,read

def stage(label,seconds,state='TRACKING'):
    t=time.time();write('fixture',state);time.sleep(seconds)
    rows=[json.loads(x) for x in open('/out/guard.log') if x.startswith('{')]
    rows=[x for x in rows if x['at']>=t]
    if state!='TRACKING':
        blocked=next(x['at'] for x in rows if x['reason'] in (state,'target_stale'))
        print(label,'blocked after',round(blocked-t,3),flush=True)
        assert not any(not x['reason'] and x['at']>=blocked for x in rows)
        return
    passes=[x for x in rows if not x['reason']];seen={x['pid'] for x in passes}
    assert passes,label
    print(label,seen,'first',round(passes[0]['at']-t,3),flush=True)
    assert len(seen)==1 and len({x['epoch'] for x in passes})==1
    return (passes[0]['pid'],passes[0]['epoch'])
p,a=stage('normal',7)
stage('stale',.55,'stale');q,b=stage('resume',2);assert p==q and a!=b
stage('expired',.22,'target_stale');stage('loss',.65,'TARGET_LOST');q,c=stage('recover',2);assert p==q and b!=c
stage('brief',.028,'target_stale');q,e=stage('brief recovery',2);assert p==q and c!=e
stage('cancel',2,'CANCELLED');q,d=stage('new',5);assert q!=p and d!=c
stage('long',4,'TARGET_LOST');assert open('/out/worker.log').read().count('\nEXIT ')==2
print('PASS')
