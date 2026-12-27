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


def inside(p):
    return len(p)==3 and all(abs(x)<b for x,b in zip(p,(3.1,3.1,1.5)))


def active(d):
    return d and d['epoch'] and fresh(d['at'],.15) and all(
        fresh(v[0]) and inside(v[1:4]) and all(map(math.isfinite,v))
        for v in (d['body'],d['target']))
