"""Isolated smoke fixture only: separate ROS caller IDs matching real adapters."""
import os,sys,json,time
assert os.getenv('ISOLATED_FIXTURE')=='yes' and os.listdir('/sys/class/net')==['lo']
import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool,String
from sensor_msgs.msg import Imu
from plan_io import read,write
role=sys.argv[1]
rospy.init_node({'state':'phase3_shadow','target':'phase4_target_adapter','body':'phase4_odom_relay'}[role])
if role=='state':
    status=rospy.Publisher('/phase3/view/status',String,queue_size=5)
    arm=rospy.Publisher('/px4/armed',Bool,queue_size=1)
    imu=rospy.Publisher('/imu',Imu,queue_size=1)
    while not rospy.is_shutdown():
        state=read('fixture') or 'IDLE';ok=state in ('TRACKING','stale')
        status.publish(String(data=json.dumps(dict(health='READY',state='TRACKING' if ok or state in ('target_stale','unauthorized') else state,authorized=ok or state=='target_stale',valid=ok))))
        arm.publish(False);m=Imu();m.header.stamp=rospy.Time.now();imu.publish(m);time.sleep(.02)
else:
    pub=rospy.Publisher('/target_ekf_odom' if role=='target' else '/experiment/planner/odom',Odometry,queue_size=1)
    m=Odometry();m.header.frame_id='world';m.pose.pose.orientation.w=1
    if role=='target':m.pose.pose.position.x=1.2
    while not rospy.is_shutdown():
        if role=='body' or read('fixture')=='TRACKING':
            m.header.stamp=rospy.Time.now()-rospy.Duration(.18 if role=='target' else .03);pub.publish(m)
        time.sleep(.03)
