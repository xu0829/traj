import json, math, os, time


def write(name, data):
    path = '/exchange/' + name
    with open(path+'.tmp', 'w') as f:
        json.dump(data, f, allow_nan=False, separators=(',', ':'))
    os.replace(path+'.tmp', path)


def read(name):
    try:
        with open('/exchange/'+name) as f:
            return json.load(f)
    except FileNotFoundError:
        return None


def fresh(stamp, limit=.30):
    return 0 <= time.time()-stamp < limit


def imu_reason(d, now=None):
    now = time.time() if now is None else now
    stamp, rx = d.get('imu'), d.get('imu_rx')
    if not all(isinstance(x,(float,int)) and math.isfinite(x) and x>0 for x in (stamp,rx)):
        return 'imu_invalid'
    if not 0 <= now-rx < .30:return 'imu_rx_stale'
    if stamp-rx > .010:return 'imu_future'
    if now-stamp >= .30:return 'imu_stale'
    return None


def inside(p):
    return len(p)==3 and all(abs(x)<b for x,b in zip(p,(3.1,3.1,1.5)))


def active(d, diag=None):
    def reject(reason):
        if diag is not None:
            diag['reason']=reason
        return False
    if not d: return reject('input_empty')
    if d.get("blocked"): return reject(d["blocked"])
    if not d['epoch']: return reject('no_epoch')
    for key,limit in (('exchange',.15),('body',.30),('target',.30)):
        stamp=d['at'] if key=='exchange' else d[key][0]
        age=time.time()-stamp
        if diag is not None: diag[key+'_age_s']=age
        if not math.isfinite(age): return reject(key+'_nonfinite')
        if age<0: return reject(key+'_future')
        if age>=limit: return reject(key+'_stale')
        if key!='exchange':
            v=d[key]
            if not all(map(math.isfinite,v)): return reject(key+'_nonfinite')
            if not inside(v[1:4]): return reject(key+'_bounds')
    return True
