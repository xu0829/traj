import json,math,socket,threading,time
import rospy
from geometry_msgs.msg import PoseStamped, PointStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool,String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker
from live import Live, MS
from display import Dashboard,marker,stamp

rospy.init_node('phase3_shadow')
if rospy.get_param('/use_sim_time',False):raise SystemExit('Refusing simulation clock')
l=Live()
lock=threading.Lock()
view=Dashboard()
# 4B telemetry only: one snapshot per batch, before any display-time restamping.
snapshot_pub=rospy.Publisher('/phase4/mission_snapshot',String,queue_size=2)
ball=rospy.Publisher('/phase3/target_marker',Marker,queue_size=4)
body=rospy.Publisher('/phase3/body_marker',Marker,queue_size=4)
colors={'observed':(.1,.9,.1),'predicted':(1,.8,.05),'confirming':(.1,.4,1.)}
status=('OFFLINE',0)

def xyz(p):return [p.x,p.y,p.z]
def now():return rospy.Time.now().to_nsec()
def odom(m):
    t=m.header.stamp.to_nsec();p=xyz(m.pose.pose.position);v=xyz(m.twist.twist.linear)
    with lock:
        if m.header.frame_id!='world' or not all(map(math.isfinite,p+v)) or (l.odom and t<l.odom[0]):
            l.reset=True;return
        l.odom=(t,p,math.hypot(*v))

def tf(m):
    for f in m.transforms:
        if (f.header.frame_id,f.child_frame_id)!=('world','map'):continue
        t=f.header.stamp.to_nsec();p=xyz(f.transform.translation)
        r=f.transform.rotation;q=xyz(r)+[r.w]
        with lock:
            if not all(map(math.isfinite,p+q)) or abs(math.hypot(*q)-1)>.001:
                l.reset=True;continue
            if l.anchor:
                old,a,b=l.anchor
                if t<old or math.dist(p,a)>.001 or abs(sum(x*y for x,y in zip(q,b)))<.999999:l.reset=True
            l.anchor=(t,p,q)

def armed(m):
    with lock:l.armed=(m.data,now())
def restart(m):
    if m.data:
        with lock:l.reset=True

def state(m):
    global status
    with lock:status=(m.data,now())

def observation(m,key):
    frame='camera_infra1_optical_frame' if key=='raw' else 'map'
    if m.header.frame_id!=frame:return
    v=m.pose.position if key in ('raw','map') else m.vector if key=='velocity' else m.point
    with lock:l.join(key,m.header.stamp.to_nsec(),xyz(v))

subs=[rospy.Subscriber(name,cls,cb,queue_size=50) for name,cls,cb in [
    ('/vins_estimator/odometry',Odometry,odom),('/tf',TFMessage,tf),('/px4/armed',Bool,armed),
    ('/vins_restart',Bool,restart),('/target/ekf/status',String,state)]]
for name,cls,key in [('/qr_target/pose',PoseStamped,'raw'),('/target/map_pose',PoseStamped,'map'),
                     ('/target/ekf/filtered',PointStamped,'filtered'),('/target/ekf/predicted',PointStamped,'predicted'),
                     ('/target/ekf/velocity',Vector3Stamped,'velocity')]:
    subs.append(rospy.Subscriber(name,cls,observation,callback_args=key,queue_size=30))

sock=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
sock.bind('/tmp/ground.cmd');sock.setblocking(False)
last=None;last_log=0
with open('/out/'+l.run+'.jsonl','w',buffering=1) as log:
    while not rospy.is_shutdown():
        try:cmd=sock.recv(8).decode('ascii')
        except BlockingIOError:cmd=''
        with lock:
            t=now();batch=l.step(t,cmd)
            anchor=l.anchor
            health=l.health
            ekf=status[0] if 0<=t-status[1]<500*MS else 'OFFLINE'
            age=(t-l.last_stamp)/MS if l.last_stamp else None
        snapshots=[]
        for event,row in batch:
            row.update(health=health,ekf_status=ekf,input_age_ms=age)
            key=(health,ekf,row['state'],row['tracking_authorized'],row['source'])
            if key!=last or cmd or row['transitions']:
                print(*key,'cmd='+cmd,'result='+row['result'],flush=True);last=key
            if row['transitions'] or cmd or row['kind']=='obs' or t-last_log>=200*MS:
                log.write(json.dumps(dict(row,command=cmd,observation=event if event['kind']=='obs' else None),allow_nan=False)+'\n');last_log=t
            if event['kind']=='obs':
                snapshots.append(dict(row,observation={'stamp':event['stamp']},anchor=anchor))
            view.update(event,row)
        if not row['tracking_authorized']:
            snapshots=[]
        snapshot_pub.publish(String(data=json.dumps(dict(now=t,rows=snapshots),allow_nan=False)))
        marker(ball,stamp(t),row['target'],colors.get(row['source'],(0,0,0)),Marker.SPHERE)
        marker(body,stamp(t),row['body'],(.8,.8,.8),Marker.SPHERE)
        time.sleep(.025)
