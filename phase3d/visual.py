"""Read-only display adapter. Display packets never enter Mission or audit."""
import csv
from decimal import Decimal
from scenarios import MS, NS


def stream(events, path):
    events = [dict(e) for e in events]
    base = events[0]['now']
    extra = []
    updates = iter(e for e in events if e['kind'] == 'obs')
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            kind = r['event']
            now = int(Decimal(r['now']) * NS)
            if kind in ('init', 'update'):
                e = next(updates)
                if now != e['now']:
                    raise ValueError('CSV update order mismatch')
                e['ekf'] = kind
                continue
            sample = dict(kind='display', scenario='historical', run=events[0]['run'],
                          now=now, t=now-base, ekf=kind)
            if r['image_stamp']:
                sample['stamp'] = int(Decimal(r['image_stamp']) * NS)
            if r['x']:
                sample['xyz'] = [float(r[k]) for k in ('x','y','z')]
                sample['vel'] = [float(r[k]) for k in ('vx','vy','vz')]
            extra.append(sample)
    return sorted(events + extra, key=lambda e: (e['now'], e['kind'] == 'end'))


def snapshot(e, row=None):
    raw = output = None
    if e['kind'] in ('obs', 'display', 'predict'):
        raw = dict(event=e.get('ekf', 'update' if e['kind']=='obs' else 'PREDICTED'),
                   simulated=e['scenario'] not in ('historical','live'), tag=e.get('tag'),
                   xyz=e.get('xyz'), vel=e.get('vel'),
                   age_ms=(e['now']-e['stamp'])/MS if 'stamp' in e else None)
    if row is not None and row['tracking_authorized']:
        output = dict(xyz=row['target'], vel=row['velocity'], source=row['source'],
                      valid=row['target_valid'], age_ms=row['observation_age_ms'],
                      yaw=row['yaw_intent_deg'])
    return {'input': raw, 'output': output}
