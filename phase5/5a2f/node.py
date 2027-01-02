import csv
import queue
import time
import rospy
from geometry_msgs.msg import PoseStamped, PointStamped, Vector3Stamped
from std_msgs.msg import String
from tracker import Tracker

rospy.init_node('tag_2b_estimator')
k = Tracker()
inbox = queue.Queue(maxsize=60)
def receive(msg):
    if msg.header.frame_id == 'map':
        try: inbox.put_nowait(msg)
        except queue.Full: rospy.logwarn_throttle(2,'2B inbox full')

def pub(key, kind):
    return rospy.Publisher('/target/ekf/'+key,kind,queue_size=5)
filtered = pub('filtered',PointStamped)
predicted = pub('predicted',PointStamped)
velocity = pub('velocity',Vector3Stamped)
status = pub('status',String)
sub = rospy.Subscriber('/target/map_pose',PoseStamped,receive,queue_size=20)

def emit(x, stamp, output):
    point = PointStamped()
    point.header.frame_id = 'map'
    point.header.stamp = stamp
    point.point.x,point.point.y,point.point.z = x[:3]
    output.publish(point)
    v = Vector3Stamped()
    v.header = point.header
    v.vector.x,v.vector.y,v.vector.z = x[3:]
    velocity.publish(v)
with open('/out/ekf.csv','w',buffering=1) as f:
    log = csv.writer(f)
    log.writerow('now image_stamp event x y z vx vy vz'.split())
    last = None
    tick = 0
    print('2B ready',flush=True)
    while not rospy.is_shutdown():
        try: msg = inbox.get(timeout=.01)
        except queue.Empty: msg = None
        now = rospy.Time.now().to_sec()
        if msg is not None:
            p = msg.pose.position
            t = msg.header.stamp.to_sec()
            ok = k.update(t,[p.x,p.y,p.z],now)
            if ok: emit(k.x,msg.header.stamp,filtered)
            log.writerow([now,t,k.reason,*(k.x if ok else ['']*6)])
        if time.monotonic() < tick: continue
        tick = time.monotonic()+.05
        state,x = k.sample(now)
        if state == 'PREDICTED': emit(x,rospy.Time.from_sec(now),predicted)
        if state != last:
            print(state,flush=True)
            last = state
        status.publish(state)
        log.writerow([now,k.stamp,state,*(x if x is not None else ['']*6)])
