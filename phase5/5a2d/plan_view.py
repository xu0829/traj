"""Live side: read-only flight data, output visualization markers only."""
import json, math, time, threading
import rospy
from timing import trace
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker,MarkerArray
from nav_msgs.msg import Odometry
from std_msgs.msg import String,Bool
from plan_io import read,write,active,fresh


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
    pub=rospy.Publisher('/phase4/view/trajectory',MarkerArray,queue_size=1)
    lock=threading.Lock();values={};rev=0
    def update(m,key):
        nonlocal rev
        received=time.time_ns()
        with lock:
            if key=='state':
                s=json.loads(m.data)
                ok=(m._connection_header['callerid']=='/phase3_shadow' and s['health']=='READY' and s['state']=='TRACKING' and s['authorized'] is True and s['valid'] is True)
                values[key]=time.time() if ok else 0
                if not ok:
                    rev+=1;values.pop('target',None)
            elif key=='arm':
                values[key]=0 if m.data else time.time()
                if m.data: rev+=1
            else:
                expected='/phase4_target_adapter' if key=='target' else '/phase4_odom_relay'
                if m._connection_header['callerid']!=expected or m.header.frame_id!='world':
                    values.pop(key,None);rev+=1;return
                p=m.pose.pose.position;q=m.pose.pose.orientation;v=m.twist.twist.linear
                values[key]=[m.header.stamp.to_sec(),p.x,p.y,p.z,v.x,v.y,v.z,q.x,q.y,q.z,q.w]
                if key=='target':
                    values['rx_ns']=received
                    trace('rx', received, m.header.stamp.to_nsec(), time.time_ns())
    seq=0
    subs=[rospy.Subscriber(t,c,update,callback_args=k,queue_size=1,tcp_nodelay=True) for k,t,c in (
        ('body','/experiment/planner/odom',Odometry),('target','/target_ekf_odom',Odometry),
        ('state','/phase3/view/status',String),('arm','/px4/armed',Bool))]
    epoch=None;previous=-1;last='';last_id=None;last_reason=None
    while not rospy.is_shutdown():
        with lock: v=values.copy();version=rev
        if previous!=version: epoch=None
        previous=version
        d=None;r=None;state='WAIT_AUTH'
        diag={}
        if not fresh(v.get('state',0),.2):
            diag['reason']='state_stale' if v.get('state') else 'not_authorized_or_invalid'
        elif not fresh(v.get('arm',0),2.5):
            diag['reason']='arm_stale_or_not_disarmed'
        else:
            state='WAIT_FRESH_WORLD_INPUT'
            if 'body' in v and 'target' in v:
                d=dict(at=time.time(),epoch=epoch or time.time_ns(),body=v['body'],target=v['target'])
                if not active(d,diag): d=None
            else: diag['reason']='body_missing' if 'body' not in v else 'target_missing'
        epoch=d['epoch'] if d else None
        seq+=1
        if d is not None: d['seq']=seq
        begin=time.time_ns()
        write('input',d)
        trace('write',seq,begin,time.time_ns(),v.get('rx_ns') if 'target' in v else None,
              d['epoch'] if d else None,diag.get('reason'))
        if d:
            state='WAIT_PLAN';r=read('result')
            if not r or r['epoch']!=epoch or not fresh(r['at'],.2): r=None
            else:
                state='HOVER' if r['hover'] else 'CURVE'
                if (epoch,r['id'])!=last_id:
                    print(json.dumps(r),flush=True);last_id=(epoch,r['id'])
        if state!=last or diag.get('reason')!=last_reason:
            now=time.time()
            ages={k:now-v[k][0] for k in ('body','target') if k in v}
            ages.update({k:now-v[k] for k in ('state','arm') if v.get(k)})
            print(json.dumps(dict(at=now,state=state,epoch=epoch,ages_s=ages,**diag)),flush=True)
            last=state;last_reason=diag.get('reason')
        pub.publish(draw(r));time.sleep(.04)

if __name__=='__main__': main()
