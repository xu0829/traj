"""Ordered inputs; historical data and simulated fixtures are deliberately separate."""
import csv
from decimal import Decimal
from uuid import uuid4

NS = 1_000_000_000
MS = 1_000_000
BASE = 1_797_680_421 * NS
PRIORITY = {'begin': -10, 'restart': -5, 'invalid': -5, 'cancel': -5,
            'done': -5, 'task': -2, 'body': -1, 'manual': 0,
            'scan': 0, 'tick': 0, 'predict': 1, 'obs': 2, 'end': 10}


def packetize(items, base, name):
    ordered = sorted(items, key=lambda e: (e['t'], PRIORITY[e['kind']]))
    run = uuid4().hex
    return [dict(e, now=base + e['t'], seq=i, run=run, scenario=name,
                 count=len(ordered)) for i, e in enumerate(ordered)]


def scenario(name):
    if name != 'recognition':
        raise ValueError('unknown fixture')
    items = []

    def add(ms, kind, case='', **payload):
        items.append(dict(t=ms * MS, kind=kind, case=case, **payload))

    def obs(ms, case='', age=45, tag=0):
        add(ms, 'obs', case, stamp=BASE + (ms-age)*MS, tag=tag,
            xyz=[1.5, (ms % 5000) / 5000, .4], vel=[0., .2, 0.])

    def task(ms, task_id, mode='RECOGNITION', case=''):
        add(ms, 'task', case, task_id=task_id, mode=mode, goal=[1., 0., 0.])

    add(0, 'begin', note='Replay started (synthetic acceptance fixture)')
    task(5000, 'normal', 'NORMAL')
    for ms in (5500, 9900, 10100, 11150):
        obs(ms, 'normal')
    add(10000, 'tick', note='Waypoint reached (NORMAL)')
    task(15000, 'recognition')
    obs(15200, 'transit')
    obs(19990, 'transit')
    add(20000, 'tick', note='Waypoint reached (RECOGNITION)')
    add(21000, 'tick', note='Position stable')
    obs(21050, 'old', age=100)
    add(21100, 'predict', 'prediction_only')
    obs(21210, 'wrong_id', tag=7)
    for ms in range(21300, 30001, 100):
        if not 25000 <= ms < 25600:
            obs(ms, {21300: 'first1', 21400: 'first2', 21500: 'first3',
                     23900: 'duplicate_task_survives', 25600: 'recover1',
                     25700: 'recover2', 25800: 'recover3'}.get(ms, ''))
    task(23850, 'recognition', case='duplicate_task')
    add(25200, 'tick', 'display_prediction')
    add(25500, 'tick', 'short_loss')
    add(30000, 'tick', note='Target observation interrupted after last sample')
    add(30500, 'tick', 'long_loss')
    obs(32000, 'isolated_recovery_frame')
    add(33500, 'tick', 'timeout')
    add(35000, 'tick', note='Target observation restored')
    obs(35000, 'restored_without_manual')
    add(35100, 'scan', 'scan_not_permission')
    add(35500, 'manual')
    for ms in (36700, 36800, 36900):
        obs(ms, 'manual_recovery' if ms == 36900 else '')
    add(37000, 'cancel', 'cancel')
    obs(37000, 'post_cancel')
    task(38000, 'restart-case')
    for ms in (39200, 39300, 39400):
        obs(ms, 'pre_restart_locked' if ms == 39400 else '')
    add(39500, 'restart', 'restart')
    obs(39500, 'post_restart')
    task(39900, 'restart-case', case='old_task')
    add(40000, 'end')
    for ms in range(0, 40001, 100):
        arrived = 10000 <= ms < 15000 or ms >= 20000
        add(ms, 'body', xyz=[1. if arrived else 0., 0., 0.], speed=0.)
    return packetize(items, BASE, name)


def historical(path):
    def ns(value):
        return int(Decimal(value) * NS)

    with open(path, newline='') as file:
        rows = list(csv.DictReader(file))
    if not rows:
        raise ValueError('empty EKF CSV')
    base = ns(rows[0]['now'])
    end = max(ns(r['now']) for r in rows) - base
    items = [dict(t=0, kind='begin', case='', note='Historical EKF observations; simulated task and body; assumed Tag ID 0'),
             dict(t=NS, kind='task', case='', task_id='historical', mode='RECOGNITION', goal=[0., 0., 0.])]
    for t in range(0, end + 1, 100*MS):
        items.append(dict(t=t, kind='body', case='', xyz=[1. if t < 2*NS else 0., 0., 0.], speed=0.))
    for row in rows:
        if row['event'] in ('init', 'update'):
            items.append(dict(t=ns(row['now'])-base, kind='obs', case='',
                              stamp=ns(row['image_stamp']), tag=0,
                              xyz=[float(row[k]) for k in ('x','y','z')],
                              vel=[float(row[k]) for k in ('vx','vy','vz')]))
    items.append(dict(t=end, kind='end', case=''))
    return packetize(items, base, 'historical')
