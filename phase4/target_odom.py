"""4B ground shadow: atomic phase3 observations in map -> world Odometry."""
import json
import math

FRESH = 300_000_000


def rotate(a, q):
    x, y, z, w = q
    i, j, k = a
    u, v, t = 2*(y*k-z*j), 2*(z*i-x*k), 2*(x*j-y*i)
    return [i+w*u+y*t-z*v, j+w*v+z*u-x*t, k+w*t+x*v-y*u]


def convert(row, now, last):
    if not (row['health']=='READY' and row['state']=='TRACKING'
            and row['tracking_authorized'] is True and row['target_valid'] is True
            and row['source']=='observed' and row['kind']=='obs'
            and row['result']=='accepted' and row['anchor']):
        return None
    stamp = row['observation']['stamp']
    tf_time, origin, q = row['anchor']  # fixed world <- map, same lock as Live.step
    if not (last < stamp <= row['now'] <= now and now-stamp <= FRESH
            and 0 <= now-tf_time <= FRESH):
        return None
    pos, vel = row['target'], row['velocity']
    if not all(len(a)==3 for a in (pos,vel,origin)) or len(q)!=4:
        return None
    if not all(map(math.isfinite, pos+vel+origin+q)):
        return None
    norm = math.hypot(*q)
    if abs(norm-1) > .001:
        return None
    q = [x/norm for x in q]
    return stamp, [a+b for a,b in zip(rotate(pos,q),origin)], rotate(vel,q)


def main():
    import rospy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    rospy.init_node('phase4_target_adapter')
    if rospy.get_param('/use_sim_time',False):
        raise SystemExit('ground shadow requires wall clock')
    pub = rospy.Publisher('/target_ekf_odom', Odometry, queue_size=2, latch=False)
    health = rospy.Publisher('/phase4/adapter_status', String, queue_size=1)
    last = count = batch_time = 0

    def receive(msg):
        nonlocal last, count, batch_time
        if msg._connection_header.get('callerid') != '/phase3_shadow':
            return
        try:
            batch = json.loads(msg.data)
            now = rospy.Time.now().to_nsec()
            if not (batch_time < batch['now'] <= now and now-batch['now'] <= FRESH):
                return
            batch_time = batch['now']
            for row in batch['rows']:
                if row['now'] != batch_time:
                    continue
                data = convert(row,rospy.Time.now().to_nsec(),last)
                if data is None:
                    continue
                stamp,p,v = data
                out = Odometry()
                out.header.stamp = rospy.Time(*divmod(stamp,10**9))
                out.header.frame_id = 'world'
                out.child_frame_id = 'target_world_aligned'
                # No board orientation estimate. Child axes parallel world, twist in world.
                out.pose.pose.orientation.w = 1.
                out.pose.pose.position.x,out.pose.pose.position.y,out.pose.pose.position.z = p
                out.twist.twist.linear.x,out.twist.twist.linear.y,out.twist.twist.linear.z = v
                pub.publish(out)
                last = stamp
                count += 1
                print(stamp,*p,*v,sep=',',flush=True)
            health.publish(String(data=json.dumps(dict(published=count,last_image_ns=last))))
        except (ValueError,TypeError,KeyError,OverflowError) as exc:
            rospy.logwarn_throttle(2,'Invalid snapshot: %s',exc)

    rospy.Subscriber('/phase4/mission_snapshot',String,receive,queue_size=2,tcp_nodelay=True)
    rospy.spin()

if __name__=='__main__':
    main()
