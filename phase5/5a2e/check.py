import csv,json,time,threading,sys,queue
from collections import Counter,deque
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped,Point,Quaternion
from sensor_msgs.msg import CameraInfo
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from tf.transformations import quaternion_from_matrix
from frames import at,project,matrix

rospy.init_node('tag_2a_check')
seconds=int(sys.argv[1]); start=time.monotonic()
lock=threading.Lock(); inbox=queue.Queue(maxsize=300)
hist={k:deque(maxlen=150) for k in ('body','camera','map')}
counts=Counter(); reasons=Counter(); info={}; points={'world':[],'map':[]}; poses=[]
out=open('/out/observations.csv','w',buffering=1); rows=csv.writer(out)
rows.writerow('stamp frame rx_age_ms wait_ms result cx cy cz qx qy qz qw body_before_ms body_after_ms map_before_ms map_after_ms bx by bz wx wy wz mx my mz'.split())
pubs={k:rospy.Publisher('/target/'+k+'_pose',PoseStamped,queue_size=2) for k in points}
status=rospy.Publisher('/target/status',String,queue_size=2)

def xyz(p):return [p.x,p.y,p.z]
def quat(q):return xyz(q)+[q.w]
def tfcb(msg):
    for f in msg.transforms:
        k=f.child_frame_id; parent=f.header.frame_id
        if (parent,k) not in [('world','body'),('body','camera'),('world','map')]:continue
        t=f.header.stamp.to_sec(); v=f.transform; p=xyz(v.translation); q=quat(v.rotation)
        with lock:
            if hist[k] and t<hist[k][-1][0]:
                hist[k].clear();counts[k+'_time_reset']+=1
            hist[k].append((t,p,q));counts[k]+=1


def camera(m):
    with lock:
        counts['camera_info']+=1
        info.update(frame=m.header.frame_id,P=list(m.P),R=list(m.R),stamp=m.header.stamp.to_sec())

def tag(m):
    try:inbox.put_nowait((m,rospy.Time.now().to_sec(),time.monotonic()))
    except queue.Full:counts['overflow']+=1
subs=[rospy.Subscriber('/tf',TFMessage,tfcb,queue_size=200),rospy.Subscriber('/camera/infra1/camera_info',CameraInfo,camera,queue_size=3),rospy.Subscriber('/qr_target/pose',PoseStamped,tag,queue_size=30)]

def publish(k,T,stamp):
    msg=PoseStamped();msg.header.frame_id=k;msg.header.stamp=stamp
    msg.pose.position=Point(*T[:3,3]);msg.pose.orientation=Quaternion(*quaternion_from_matrix(T))
    pubs[k].publish(msg);points[k].append(T[:3,3].copy())
def nearby(samples,t):
    # at() only consumes the first stamp >= t and its immediate predecessor.
    lo,hi=0,len(samples)
    while lo<hi:
        mid=(lo+hi)//2
        if samples[mid][0]<t:lo=mid+1
        else:hi=mid
    if lo==len(samples):return []
    return [samples[lo-1],samples[lo]] if lo else [samples[lo]]

def handle(item):
    msg,rx,arr=item;t=msg.header.stamp.to_sec();frame=msg.header.frame_id
    p=xyz(msg.pose.position);q=quat(msg.pose.orientation);age=rx-t;wait=time.monotonic()-arr
    with lock:
        h={k:nearby(v,t) for k,v in hist.items()}; ci=info.copy()
    b=at(h['body'],t);c=at(h['camera'],t);a=at(h['map'],t,True)
    w=m=None
    if frame!='camera_infra1_optical_frame' or frame!=ci.get('frame'):result='bad_frame_or_no_info'
    elif abs(t-ci['stamp'])>.7 or not np.allclose(ci['R'],np.eye(3).flatten(),atol=1e-5):result='check_camera_info'
    elif not t or age<-.05 or age+wait>.65:result='stale_or_clock'
    elif matrix(p,q) is None or p[2]<=0:result='bad_pose'
    elif not b or not c:result='no_body_or_camera_sync'
    else:
        w,m=project(b[0],c[0],a[0] if a else None,p,q)
        publish('world',w,msg.header.stamp);poses.append(b[0][:3,3].copy())
        if m is not None:publish('map',m,msg.header.stamp)
        result='map_ok' if a else 'world_only_no_map_sync'
    reasons[result]+=1
    def pos(T):return T[:3,3] if T is not None else ['']*3
    rows.writerow([t,frame,age*1000,wait*1000,result,*p,*q,*(b[1:] if b else ['','']),*(a[1:] if a else ['','']),*pos(b[0] if b else None),*pos(w),*pos(m)])

def stats(v):
    if not len(v):return {'n':0}
    x=np.array(v);mid=np.median(x,axis=0);r=np.linalg.norm(x-mid,axis=1)
    return dict(n=len(v),median_m=mid.tolist(),span_xyz_m=np.ptp(x,axis=0).tolist(),p95_radius_m=float(np.percentile(r,95)),max_radius_m=float(max(r)))

pending=deque();last=0
try:
    while not rospy.is_shutdown():
        now=time.monotonic();elapsed=now-start
        if elapsed>6 and not counts["body"]:
            print("No world-body TF: check VINS initialization. Diagnostic only.");break
        if elapsed>=seconds:break
        while not inbox.empty():pending.append(inbox.get_nowait())
        while pending:
            stamp=pending[0][0].header.stamp.to_sec()
            with lock:ready=all(v and v[-1][0]>=stamp for v in hist.values())
            if not ready and now-pending[0][2]<.35:break
            handle(pending.popleft())
        if elapsed-last>=1:
            with lock:cnt=dict(counts)
            line=f'{elapsed:.0f}s info={cnt.get("camera_info",0)} bodyTF={cnt.get("body",0)} mapTF={cnt.get("map",0)} tag={sum(reasons.values())} {dict(reasons)}'
            print(line,flush=True);status.publish(line);last=elapsed
        time.sleep(.01)
finally:
    for s in subs:s.unregister()
    with lock:
        result=dict(duration_s=time.monotonic()-start,counts=dict(counts),camera=info.copy(),results=dict(reasons),unprocessed_end=len(pending)+inbox.qsize(),body=stats(poses),world=stats(points['world']),map=stats(points['map']))
        out.flush()
    with open('/out/summary.json','w') as f:json.dump(result,f,indent=2)
    print('map:',result['map'],'body:',result['body'])
    if not points['map']:print('NO MAP SAMPLES: not a stability test')
