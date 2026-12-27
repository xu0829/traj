"""Offline mission policy. No ROS, hardware or actuation interfaces."""
import math
from scenarios import MS, NS


class Mission:
    def __init__(self):
        self.run = None
        self.seq = -1
        self.now = None
        self.body = None
        self.task = None
        self.seen = set()
        self.state = 'IDLE'
        self.reason = 'initial'
        self.stable_since = None
        self.authorized_at = None
        self.streak = []
        self.last = None
        self.lost_at = None
        self.deadline = None
        self.transitions = []

    def go(self, state, reason):
        self.reason = reason
        if self.state != state:
            self.state = state
            self.transitions.append({'state': state, 'reason': reason})

    def clear(self):
        self.stable_since = self.authorized_at = None
        self.streak.clear()
        self.last = self.lost_at = self.deadline = None

    def finish(self, state, reason):
        self.task = None
        self.clear()
        self.go(state, reason)

    def stable(self):
        return self.body is not None and self.now - self.body['now'] <= 300*MS and (
            math.dist(self.body['xyz'], self.task['goal']) <= .15 and self.body['speed'] <= .10)

    def advance(self):
        if not self.task:
            return
        if self.body is not None and self.now - self.body['now'] > 300*MS:
            self.body = None
            self.finish('INVALIDATED', 'body_stale')
            return
        if self.state in ('NAVIGATING', 'STABILIZING', 'WAIT_TARGET', 'CONFIRMING'):
            if not self.stable():
                self.clear()
                self.go('NAVIGATING', 'outside_stability_gate')
            elif self.state == 'NAVIGATING':
                self.stable_since = self.now
                self.go('STABILIZING', 'inside_stability_gate')
            elif self.state == 'STABILIZING' and self.now - self.stable_since >= NS:
                if self.task['mode'] == 'NORMAL':
                    self.finish('COMPLETED', 'normal_waypoint_stable')
                else:
                    self.authorized_at = self.now
                    self.go('WAIT_TARGET', 'recognition_waypoint_stable')
        if self.state == 'TRACKING' and self.now - self.last['stamp'] >= 500*MS:
            self.lost_at = self.last['stamp'] + 500*MS
            self.deadline = self.lost_at + 3*NS
            self.streak.clear()
            self.go('TARGET_LOST', 'observation_timeout')
        if self.state == 'TARGET_LOST' and self.now >= self.deadline:
            self.clear()
            self.go('WAIT_MANUAL', 'recovery_window_expired')
        if self.streak and self.state in ('CONFIRMING', 'TARGET_LOST') and self.now - self.streak[-1]['stamp'] > 450*MS:
            self.streak.clear()
            if self.state == 'CONFIRMING':
                self.go('WAIT_TARGET', 'confirmation_expired')

    def observe(self, e):
        if self.state not in ('WAIT_TARGET', 'CONFIRMING', 'TRACKING', 'TARGET_LOST'):
            return 'unauthorized'
        floor = self.lost_at if self.state == 'TARGET_LOST' else self.authorized_at
        if e['stamp'] <= floor:
            rejection = 'before_authorization_or_loss'
        elif not 0 <= self.now - e['stamp'] <= 300*MS:
            rejection = 'invalid_age'
        elif e['tag'] != 0:
            rejection = 'wrong_id'
        elif not all(len(e[k]) == 3 and all(map(math.isfinite, e[k])) for k in ('xyz','vel')):
            rejection = 'invalid_vector'
        else:
            rejection = None
        if rejection:
            self.streak.clear()
            if self.state == 'CONFIRMING':
                self.go('WAIT_TARGET', rejection)
            return rejection
        prev = self.streak[-1] if self.streak else self.last
        if prev and e['stamp'] <= prev['stamp']:
            return 'duplicate_or_out_of_order'
        if self.state == 'TRACKING':
            self.last = e
        else:
            if self.streak and e['stamp'] - self.streak[-1]['stamp'] > 150*MS:
                self.streak.clear()
            self.streak.append(e)
            if len(self.streak) == 3:
                recovering = self.state == 'TARGET_LOST'
                self.last = e
                self.streak.clear()
                self.lost_at = self.deadline = None
                self.go('TARGET_LOCKED', 'reacquired' if recovering else 'confirmed')
                self.go('TRACKING', 'lock_active')
            elif self.state != 'TARGET_LOST':
                self.go('CONFIRMING', 'collecting_real_frames')
        return 'accepted'

    def apply(self, e):
        if e['kind'] == 'begin' and e['seq'] == 0 and e['run'] != self.run:
            self.__init__()
            self.run = e['run']
        if self.run is None or e['run'] != self.run or e['seq'] != self.seq + 1:
            raise ValueError('wrong run or missing/out-of-order input')
        self.seq = e['seq']
        self.transitions = []
        k, result = e['kind'], ''
        regressed = self.now is not None and e['now'] < self.now
        self.now = e['now']
        if regressed or k in ('invalid', 'restart'):
            self.body = None
            self.finish('INVALIDATED', 'time_regression' if regressed else k)
        elif k in ('cancel', 'done'):
            self.finish('CANCELLED' if k == 'cancel' else 'COMPLETED', k)
        else:
            if k == 'task':
                if e['task_id'] not in self.seen:
                    self.seen.add(e['task_id'])
                    self.clear()
                    self.task = e
                    self.go('NAVIGATING', 'new_task')
                else:
                    result = 'duplicate_task'
            if k == 'body':
                if self.task and self.body and self.now - self.body['now'] > 300*MS:
                    self.finish('INVALIDATED', 'body_stale')
                self.body = e
            self.advance()
            if k == 'obs':
                result = self.observe(e)
            elif k == 'manual' and self.state == 'WAIT_MANUAL' and self.stable():
                self.stable_since = self.now
                self.go('STABILIZING', 'manual_reauthorization')
            elif k == 'scan':
                result = 'scan_event_only'
        sample = self.last if self.state == 'TRACKING' else (
            self.streak[-1] if self.state == 'CONFIRMING' and self.streak else None)
        age = self.now - sample['stamp'] if sample else None
        display = ('confirming' if self.state == 'CONFIRMING' else
                   'predicted' if sample and age > 300*MS else 'observed') if sample else None
        xyz = ([x + v * age / NS for x, v in zip(sample['xyz'], sample['vel'])]
               if display == 'predicted' else sample['xyz'] if sample else None)
        body = self.body['xyz'] if self.body else None
        yaw = None
        if self.state == 'TRACKING' and body:
            dx, dy = xyz[0] - body[0], xyz[1] - body[1]
            if math.hypot(dx, dy) > 1e-6:
                yaw = math.degrees(math.atan2(dy, dx))
        return {**{k: e[k] for k in ('run', 'seq', 't', 'now', 'kind', 'case', 'scenario', 'count')},
                'state': self.state, 'reason': self.reason, 'result': result,
                'task': self.task['mode'] if self.task else None,
                'task_id': self.task['task_id'] if self.task else None,
                'tracking_authorized': self.state == 'TRACKING',
                'observation_allowed': self.authorized_at is not None,
                'recover_until_ns': self.deadline, 'confirm_count': len(self.streak),
                'target_valid': display == 'observed', 'observation_age_ms': age / MS if age is not None else None,
                'source': display, 'target': xyz, 'body': body,
                'velocity': sample['vel'] if sample else None, 'yaw_intent_deg': yaw,
                'transitions': self.transitions}
