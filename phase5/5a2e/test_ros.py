import ast,collections,json,time,rospy,rosbag,runpy
from pathlib import Path
from health_check import fresh
from frames import at
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
assert fresh('100 99 99',100) and not fresh('100 99 90',100) and not fresh('100 99 99',103)
node=next(x for x in ast.parse(Path('/light/check.py').read_text()).body if getattr(x,'name','')=='nearby')
exec(compile(ast.Module(body=[node],type_ignores=[]),'nearby','exec'))
for stamps in ([],[0],[0,.1,.1,.2],[1,2]):
    q=collections.deque((t,[0,0,0],[0,0,0,1]) for t in stamps)
    for t in (-1,0,.05,.1,.15,.2,.3,1,1.5,2,3):
        a=at(list(q),t);b=at(nearby(q,t),t)
        assert (a is None)==(b is None) and (a is None or a[1:]==b[1:] and (a[0]==b[0]).all())
rospy.init_node('offline_test')
seen={}
subs=[rospy.Subscriber(t,String,lambda m,k:seen.update({k:m.data}),callback_args=t) for t in ['/phase3/view/status','/phase4/mission_snapshot','/target/status','/target/ekf/status']]
pubs={}
with rosbag.Bag('/test.bag') as bag:
    samples={}
    for t,m,_ in bag.read_messages(topics=['/imu','/vins_estimator/odometry']):
        samples[t]=m
        if len(samples)==2:break
for k,c in [('/imu',Imu),('/vins_estimator/odometry',Odometry)]:pubs[k]=rospy.Publisher(k,c,queue_size=1)
for _ in range(100):
    for k,p in pubs.items():p.publish(samples[k])
    time.sleep(.1)
    if len(seen)==4 and Path('/state/latest').exists() and fresh(Path('/state/latest').read_text(),time.monotonic()) and Path('/exchange/input').exists():break
assert len(seen)==4 and fresh(Path('/state/latest').read_text(),time.monotonic()),seen
assert not json.loads(seen['/phase3/view/status'])['authorized']
assert json.loads(Path('/exchange/input').read_text()) is None
assert not any('marker' in t or '/phase4/view/trajectory' in t for t,_ in rospy.get_published_topics())
time.sleep(2.6)
assert not fresh(Path('/state/latest').read_text(),time.monotonic())
print('PASS: isolated ROS status, no authorization, no markers, watchdog live/stale')
