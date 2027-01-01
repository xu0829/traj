"""Passive receipt timestamps; never publish or attempt recovery."""
import os,time,threading

def main():
    import rospy
    from rospy.msg import AnyMsg
    rospy.init_node('phase5_health_rx',anonymous=True,disable_rosout=True,disable_rostime=True)
    lock=threading.Lock()
    stamps=[0.,0.]
    def seen(_,i):
        with lock:stamps[i]=time.monotonic()
    subs=[rospy.Subscriber(t,AnyMsg,seen,callback_args=i,queue_size=1) for i,t in enumerate(('/imu','/vins_estimator/odometry'))]
    from xmlrpc.client import ServerProxy
    master=ServerProxy(os.environ['ROS_MASTER_URI'])
    generation=master.getPid('/phase5_health_rx')[2]
    check=time.monotonic()+10
    while not rospy.is_shutdown():
        with lock:a,b=stamps
        now=time.monotonic()
        with open('/state/latest.tmp','w') as f:f.write('%f %f %f\n'%(now,a,b))
        os.replace('/state/latest.tmp','/state/latest')
        if now>=check:
            check=now+10
            if now-min(a,b)>2:
                try:
                    if master.getPid('/phase5_health_rx')[2]!=generation:return 1
                except OSError:pass
        time.sleep(.5)
    return 0
if __name__=='__main__':raise SystemExit(main())
