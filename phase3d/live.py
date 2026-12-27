"""Ground-only adapter. No transport or flight controller publishers."""
import math
from uuid import uuid4
from mission import Mission
from scenarios import MS, NS


def in_map(p, origin, q):
    # Inverse unit quaternion rotates world displacement into map.
    x,y,z,w=q
    a,b,c=[i-j for i,j in zip(p,origin)]
    u,v,t=2*(y*c-z*b),2*(z*a-x*c),2*(x*b-y*a)
    return [a-w*u+y*t-z*v,b-w*v+z*u-x*t,c-w*t+x*v-y*u]


class Live:
    def __init__(self):
        self.m=Mission()
        self.run=uuid4().hex
        self.odom=self.anchor=self.armed=self.start=None
        self.reset=False
        self.parts={}
        self.frames=[]
        self.last_stamp=0
        self.health='STARTING'

    def join(self,key,stamp,data):
        if stamp<=self.last_stamp or not all(map(math.isfinite,data)):return
        slot=self.parts.setdefault(stamp,{})
        slot[key]=data
        if len(self.parts)>128:self.parts.pop(next(iter(self.parts)))
        if all(k in slot for k in ('raw','map','filtered','velocity')) and 'predicted' not in slot:
            self.frames.append((stamp,slot['filtered'],slot['velocity']))
            self.last_stamp=stamp
            self.parts.pop(stamp,None)

    def check(self,now):
        if not self.armed or not 0<=now-self.armed[1]<=2500*MS:return 'WAIT_ARM_STATUS'
        if self.armed[0]:return 'ARMED_BLOCKED'
        if not self.odom or not 0<=now-self.odom[0]<=300*MS:return 'WAIT_VINS'
        if not self.anchor or not 0<=now-self.anchor[0]<=300*MS:return 'WAIT_MAP'
        return 'READY'

    def step(self,now,cmd=''):
        batch=[]
        def emit(kind,**kw):
            event=dict(run=self.run,seq=self.m.seq+1,scenario='live',count=-1,case='',
                       kind=kind,now=now,t=now-self.start,**kw)
            batch.append((event,self.m.apply(event)))
        if self.start is None:
            self.start=now
            emit('begin')
        self.health=self.check(now)
        if self.reset or now<self.m.now:
            self.reset=False
            self.odom=self.anchor=None
            self.health='RESET'
            self.last_stamp=0
            emit('restart')
        if self.health!='READY':
            self.frames.clear();self.parts.clear()
            emit('invalid' if self.m.task or self.m.body else 'tick')
            return batch
        _,p,speed=self.odom
        xyz=in_map(p,*self.anchor[1:])
        emit('body',xyz=xyz,speed=speed)
        if cmd in ('r','n'):
            emit('task',task_id=str(self.m.seq),mode='RECOGNITION' if cmd=='r' else 'NORMAL',goal=xyz)
        elif cmd in ('a','s','c'):
            emit({'a':'manual','s':'scan','c':'cancel'}[cmd])
        for stamp,pos,vel in self.frames:
            emit('obs',stamp=stamp,xyz=pos,vel=vel,tag=0,ekf='filtered')
        self.frames.clear()
        return batch
