"""Live side: read-only flight data, output visualization markers only."""
import json, math, time, threading
import rospy
from timing import trace
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker,MarkerArray
from nav_msgs.msg import Odometry
from std_msgs.msg import String,Bool
from plan_io import read,write,active,fresh


# Keep only the process during a short loss. Every edge still clears epoch and target.
TEMPORARY = ('target_stale', 'TARGET_LOST')

def status_reason(s, caller):
    if caller != '/phase3_shadow' or not isinstance(s, dict) or s.get('health') != 'READY':
        return 'INVALIDATED'
    state = s.get('state')
    if state == 'TRACKING':
        if s.get('authorized') is not True:
            return 'unauthorized'
        if s.get('valid') is False:
            return 'target_stale'
        return None if s.get('valid') is True else 'INVALIDATED'
    if state == 'TARGET_LOST':
        return state if s.get('authorized') is False and s.get('valid') is False else 'INVALIDATED'
    return state if isinstance(state, str) and state and state != 'target_stale' else 'INVALIDATED'


def draw(r):
    a=MarkerArray()
    for i,kind in enumerate((Marker.LINE_STRIP,Marker.SPHERE,Marker.ARROW,Marker.SPHERE)):
        m=Marker(ns='elastic_shadow',id=i,type=kind)
        a.markers.append(m)
        m.header.frame_id='world';m.header.stamp=rospy.Time.now()
        m.lifetime=rospy.Duration(.3);m.pose.orientation.w=1
        if not r or (i in (0,3) and r['hover']):
            m.action=Marker.DELETE;continue
        m.color.r,m.color.g,m.color.b,m.color.a=(0,.55,.88,1) if not i else (1,.08,.04,1)
        if not i:
            m.scale.x=.025;m.points=[Point(*v) for v in r['points']]
        elif i==3:
            # Actual polynomial endpoint, not a separately computed display goal.
            m.pose.position=Point(*r['points'][-1])
            m.color.r,m.color.g,m.color.b=1,.82,.04
            m.scale.x=m.scale.y=m.scale.z=.09
        else:
            m.pose.position=Point(*r['p'])
            m.scale.x,m.scale.y,m.scale.z=(.075,)*3 if i==1 else (.22,.028,.032)
            if i==2:
                m.pose.orientation.z=math.sin(r['yaw']/2);m.pose.orientation.w=math.cos(r['yaw']/2)
    return a


def main():
    rospy.init_node('phase4_plan_view')
    if rospy.get_param('/use_sim_time',False): raise SystemExit('wall clock required')
    import sys
    from sensor_msgs.msg import Imu
    from guard import reject
    from plan_io import imu_reason
    pub=rospy.Publisher('/phase4/view/trajectory',MarkerArray,queue_size=1) if "--fox" in sys.argv else None
    lock=threading.Lock(); wake=threading.Event()
    v=dict(state=0,arm=0,imu=0,blocked='IDLE',task=time.time_ns())
    epoch=None
    def update(m,key):
        nonlocal epoch
        received=time.time_ns()
        with lock:
            if key=='imu':
                v['imu_rx']=received/1e9
                a=m.linear_acceleration;w=m.angular_velocity
                v[key]=m.header.stamp.to_sec() if all(map(math.isfinite,(a.x,a.y,a.z,w.x,w.y,w.z))) else 0
                fault=imu_reason(v)
                if fault:
                    epoch=None;wake.set()
                    v['imu_fault']=fault
                return
            if key=='state':
                try:s=json.loads(m.data)
                except ValueError:s={}
                reason=status_reason(s,(m._connection_header or {}).get('callerid'))
                if reason!=v['blocked']:
                    epoch=None;v.pop('target',None);wake.set()
                    if reason and reason not in TEMPORARY:v['task']=received
                v.update(state=received/1e9,blocked=reason)
            elif key=='arm':
                v[key]=0 if m.data else received/1e9
                if m.data:v['task']=received;epoch=None;wake.set()
            else:
                expected='/phase4_target_adapter' if key=='target' else '/phase4_odom_relay'
                if m._connection_header.get('callerid')!=expected or m.header.frame_id!='world':
                    v.pop(key,None);v['task']=received;epoch=None;wake.set();return
                p=m.pose.pose.position;q=m.pose.pose.orientation;w=m.twist.twist.linear
                row=[m.header.stamp.to_sec(),p.x,p.y,p.z,w.x,w.y,w.z,q.x,q.y,q.z,q.w]
                if not all(map(math.isfinite,row)):
                    v.pop(key,None);epoch=None;v['task']=received;wake.set();return
                if key in v and row[0]<v[key][0]:return
                v[key]=row
                if key=='target':
                    v['rx_ns']=received;wake.set()
                    trace('rx',received,m.header.stamp.to_nsec(),time.time_ns())
    subs=[rospy.Subscriber(t,c,update,callback_args=k,queue_size=32 if k=='state' else 1,tcp_nodelay=True) for k,t,c in (
        ('body','/experiment/planner/odom',Odometry),('target','/target_ekf_odom',Odometry),
        ('state','/phase3/view/status',String),('arm','/px4/armed',Bool),('imu','/imu',Imu))]
    seq=0;last=None;last_id=None
    while not rospy.is_shutdown():
        wake.wait(.04);wake.clear()
        with lock:
            seq+=1;diag={};now=time.time()
            d=dict(v,at=now,seq=seq,epoch=epoch or time.time_ns())
            for key,limit in [('arm',2.5),('state',.2)]:
                if not fresh(d[key],limit):d['blocked']=key+'_stale';break
            else:
                issue=v.pop('imu_fault',None) or imu_reason(d,now)
                if issue and (not d['blocked'] or d['blocked'] in TEMPORARY):
                    d['blocked']=issue
            if not d['blocked']:
                if 'body' not in d:d['blocked']='body_missing'
                elif 'target' not in d:d['blocked']='target_stale'
                elif not active(d,diag):d['blocked']=diag['reason']
            epoch=d['epoch']=None if d['blocked'] else d['epoch']
            begin=time.time_ns();write('input',d)
        trace("imu_sample",seq,d.get("imu_rx"),d.get("imu"),d.get("blocked"))
        trace('write',seq,begin,time.time_ns(),d.get('rx_ns'),epoch,d['blocked'])
        r=read('result') if epoch else None
        if r and (not fresh(r['checked'],.04) or reject(d,r)):r=None
        state='CURVE' if r else ('WAIT_AUTH' if d['blocked'] else 'WAIT_PLAN')
        if r and (epoch,r['id'])!=last_id:
            print(json.dumps({k:r[k] for k in ('at','epoch','id','hover','p','yaw')}),flush=True);last_id=(epoch,r['id'])
        key=(state,d['blocked'],epoch)
        if key!=last:
            print(json.dumps(dict(at=now,state=state,epoch=epoch,reason=d['blocked'])),flush=True);last=key
        if pub and pub.get_num_connections():pub.publish(draw(r))

if __name__=='__main__': main()
