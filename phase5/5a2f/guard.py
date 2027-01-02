"""5A-2G: diagnostic decisions only. No ROS publisher or control transport."""
import json, math, os, time
from plan_io import imu_reason, active, fresh, inside, read, write

HOLD_LIMIT=2.0  # process retention only; never extends validity

def lifecycle(reason,elapsed):
    if elapsed>=HOLD_LIMIT: return 'reset'
    if not reason: return 'run'
    return 'hold' if reason in ('target_stale','TARGET_LOST') else 'reset'

def invalid(d):
    if not d: return 'input_empty'
    if not fresh(d['at'],.15): return 'exchange_stale'
    for key,limit in [('arm',2.5),('state',.2)]:
        if not fresh(d.get(key,0),limit):return key+'_stale'
    issue=imu_reason(d)
    if issue:return issue
    if d.get('blocked'):
        if d["blocked"] in ("TARGET_LOST","target_stale") and (not d.get("body") or not fresh(d["body"][0])):return "body_stale"
        return d["blocked"]
    if not d.get('task'): return 'no_task'
    diag={}
    if not active(d,diag):return diag['reason']

def reject(d,c):
    reason=invalid(d)
    if reason:return reason
    if not c:return 'wait_new_curve'
    if (c['epoch'],c['task'])!=(d['epoch'],d['task']):return 'old_task'
    if not fresh(c['at'],.08) or not fresh(c['cmd'],.15) or not fresh(c['hb'],.2):return 'stale_candidate'
    if c['hover'] or c['id']!=c['cmd_id'] or c['flag']!=1:return 'unmatched'
    if not (0<c['after']<=c['ack']<=c['start']-.03<=c['start']<=c['cmd']<=time.time()<c['end']):return 'old_curve'
    if not inside(c['p']) or len(c['fields'])!=16 or not all(map(math.isfinite,[c['yaw'],c['end']]+c['fields'])):return 'invalid_values'

def main():
    previous=None
    write('result',None)
    print('READY guard',flush=True)
    last_cmd=None
    barrier=0.0;was_valid=False
    while True:
        c=read('candidate'); d=read('input')
        # The guard can observe a timeout between two worker polls. Latch that
        # edge until the worker has required a fresh planner acknowledgement.
        valid=not invalid(d)
        if was_valid and not valid:
            barrier=time.time();write('barrier',barrier)
        was_valid=valid
        reason=reject(d,c)
        if not reason and c['after']<=barrier:reason='wait_recovery_ack'
        if not reason:
            try:
                for pid in (c['worker'],c['pid']):os.kill(pid,0)
            except ProcessLookupError:reason='process_exit'
        now=time.time()
        key=(reason,d and d.get('epoch'))
        if key!=previous or (not reason and c["cmd"]!=last_cmd):
            last_cmd=c and c["cmd"]
            write('result',None if reason else dict(c,checked=now))
            print(json.dumps(dict(at=now,reason=reason,epoch=key[1],seq=d and d.get('seq'),
                      cmd=c and c['cmd'],traj=c and c['id'],pid=c and c['pid'])),flush=True)
        previous=key
        time.sleep(.01)

if __name__=='__main__':main()
