"""Run only in a network-disabled container with its own ROS master."""
import json, math, os, subprocess, time, signal
from collections import deque
import rospy
from timing import trace
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PolyTraj, PositionCommand, OccMap3d
from shadow_grid import make_grid
from plan_io import read, write, active, fresh, inside

NS='/experiment/planner/'

def sample(m):
    if m.hover:
        return [list(m.hover_p)] if inside(m.hover_p) else []
    axes=(m.coef_x,m.coef_y,m.coef_z)
    if m.order!=5 or not m.duration or any(len(a)!=6*len(m.duration) for a in axes):
        return []
    pts=[]
    for i,d in enumerate(m.duration):
        if not math.isfinite(d) or d<=0: return []
        for j in range(0 if not i else 1,17):
            p=[]
            for axis in axes:
                x=0.
                for c in axis[i*6:i*6+6]: x=x*d*j/16+c
                p.append(x)
            if not inside(p): return []
            pts.append(p)
    return pts


def odom(v):
    m=Odometry()
    m.header.frame_id='world'
    m.header.stamp=rospy.Time.from_sec(v[0])
    p,q,w=m.pose.pose.position,m.pose.pose.orientation,m.twist.twist.linear
    p.x,p.y,p.z,w.x,w.y,w.z,q.x,q.y,q.z,q.w=v[1:]
    return m


def main():
    rospy.init_node('isolated_shadow')
    grid=rospy.Publisher('/drone0/gridmap_inflate',OccMap3d,queue_size=1,latch=True)
    g=make_grid();g.header.stamp=rospy.Time.now();grid.publish(g)
    body=rospy.Publisher(NS+'odom',Odometry,queue_size=1)
    target=rospy.Publisher('/target_ekf_odom',Odometry,queue_size=1)
    trigger=rospy.Publisher(NS+'trigger',PoseStamped,queue_size=1)
    recent=deque(maxlen=6)
    cmd=None
    def on_traj(m):
        recent.append(m)
    def on_cmd(m):
        nonlocal cmd
        cmd=m
    rospy.Subscriber(NS+'trajectory',PolyTraj,on_traj,queue_size=1)
    rospy.Subscriber(NS+'position_cmd',PositionCommand,on_cmd,queue_size=1)
    print('READY isolated master',flush=True)
    while not rospy.is_shutdown():
        begin=time.time_ns()
        d=read('input')
        end=time.time_ns()
        ok=active(d)
        trace('read',begin,end,d and d.get('seq'),ok,'idle')
        if not ok:
            time.sleep(.04);continue
        epoch=d['epoch']; start=time.time(); sent=False; count=0; last=None
        recent.clear();cmd=None
        proc=subprocess.Popen(['roslaunch','--wait','/ws/planner_shadow.launch'],start_new_session=True)
        diag={};previous=time.monotonic()
        try:
            while not rospy.is_shutdown() and proc.poll() is None:
                begin=time.time_ns()
                d=read('input')
                end=time.time_ns()
                tick=time.monotonic()
                diag=dict(at=time.time(),loop_s=tick-previous)
                previous=tick
                ok=active(d,diag)
                trace('read',begin,end,d and d.get('seq'),ok,diag.get('reason'),proc.pid,time.time_ns())
                if not ok: break
                if d['epoch']!=epoch:
                    diag['reason']='epoch_changed';break
                if all(p.get_num_connections() for p in (grid,body,target,trigger)):
                    b=odom(d['body']); t=odom(d['target']);body.publish(b);target.publish(t)
                    if not sent:
                        trigger.publish(PoseStamped(header=t.header,pose=t.pose.pose));sent=True
                c=cmd
                m=next((t for t in reversed(tuple(recent)) if c and t.traj_id==c.trajectory_id),None)
                if sent and m and c and m.start_time.to_sec()>=start and fresh(c.header.stamp.to_sec(),.2) and c.header.stamp.to_sec()>=start:
                    pts=sample(m); p=[c.position.x,c.position.y,c.position.z]
                    if pts and inside(p) and math.isfinite(c.yaw) and (m.hover or time.time()<m.start_time.to_sec()+sum(m.duration)):
                        write('result',dict(epoch=epoch,at=time.time(),id=m.traj_id,points=pts,p=p,yaw=c.yaw,hover=m.hover))
                        if last!=m.traj_id:
                            count+=1;last=m.traj_id
                            print('PLAN',epoch,m.traj_id,len(pts),pts[0],pts[-1],flush=True)
                time.sleep(.04)
            else:
                diag=dict(at=time.time(),reason='shutdown' if rospy.is_shutdown() else 'process_exit')
        except Exception as exc:
            diag=dict(at=time.time(),reason='exception',error=type(exc).__name__)
            raise
        finally:
            write('result',None)
            diag.update(epoch=epoch,plans=count,pid=proc.pid,exit_before_signal=proc.poll(),input=d)
            print('RESET',epoch,count,json.dumps(diag,separators=(',',':')),flush=True)
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try: proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            time.sleep(.2)

if __name__=='__main__': main()
