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


def planner_present():
    # Dedicated PID namespace. roslaunch children may form separate groups.
    from pathlib import Path
    for path in Path('/proc').glob('[0-9]*/comm'):
        try:
            if path.read_text().strip() in ('nodelet','traj_server'):return True
        except (ProcessLookupError,FileNotFoundError):continue
        except OSError:return True
    return False


def cleanup(proc,trigger):
    print('CLEANUP',time.time(),proc.pid,flush=True)
    start=time.monotonic();quiet=None
    for sig,deadline in ((signal.SIGINT,3),(signal.SIGTERM,5),(signal.SIGKILL,8)):
        if proc.poll() is None:
            try:os.killpg(proc.pid,sig)
            except ProcessLookupError:pass
        while time.monotonic()-start<deadline:
            if proc.poll() is not None and not trigger.get_num_connections() and not planner_present():
                quiet=quiet or time.monotonic()
                if time.monotonic()-quiet>=.35:return True
            else:quiet=None
            time.sleep(.05)
    return False


def main():
    rospy.init_node('isolated_shadow')
    grid=rospy.Publisher('/drone0/gridmap_inflate',OccMap3d,queue_size=1,latch=True)
    g=make_grid();g.header.stamp=rospy.Time.now();grid.publish(g)
    body=rospy.Publisher(NS+'odom',Odometry,queue_size=1)
    target=rospy.Publisher('/target_ekf_odom',Odometry,queue_size=1)
    trigger=rospy.Publisher(NS+'trigger',PoseStamped,queue_size=1)
    from guard import invalid,lifecycle
    from quadrotor_msgs.msg import ReplanState
    from std_msgs.msg import Empty
    recent=deque(maxlen=12);acks=deque(maxlen=8);cmd=None;hb=0
    def on_cmd(m):
        nonlocal cmd
        cmd=m
    def beat(_):
        nonlocal hb
        hb=time.time()
    def confirm(m):
        if m.state==0:acks.append((m.header.stamp.to_sec(),m.target.header.stamp.to_sec()))
    subs=[rospy.Subscriber(NS+'trajectory',PolyTraj,recent.append,queue_size=2),
          rospy.Subscriber(NS+'position_cmd',PositionCommand,on_cmd,queue_size=1),
          rospy.Subscriber(NS+'heartbeat',Empty,beat,queue_size=1)]
    print('READY isolated master',flush=True)
    while not rospy.is_shutdown():
        d=read('input')
        if invalid(d):time.sleep(.04);continue
        if trigger.get_num_connections() or planner_present():
            print('FAULT_LOCK',time.time(),0,'unexpected existing planner',flush=True)
            while not rospy.is_shutdown():time.sleep(.25)
            return
        task=d['task'];epoch=None;held=None;count=0;last=None;watch=None;ack=None
        proc=subprocess.Popen(['roslaunch','--wait','/ws/planner_shadow.launch'],start_new_session=True)
        print('START',time.time(),proc.pid,task,flush=True)
        diag={};sent=False;after=0
        try:
            while not rospy.is_shutdown() and proc.poll() is None:
                begin=time.time_ns();d=read('input');end=time.time_ns();tick=time.monotonic()
                reason=invalid(d)
                if d and task!=d.get('task'):reason='task_changed'
                diag=dict(at=time.time(),reason=reason)
                trace('read',begin,end,d and d.get('seq'),not reason,reason,proc.pid,time.time_ns())
                op=lifecycle(reason,tick-held if held is not None else 0)
                if op=='reset':
                    if not reason:diag['reason']='hold_timeout'
                    break
                if op=='hold':
                    if held is None:
                        held=tick;write('candidate',None);print('HOLD',time.time(),proc.pid,reason,flush=True)
                    time.sleep(.015);continue
                if held is not None or epoch!=d['epoch'] or (read('barrier') or 0)>after:
                    write('candidate',None);held=None;epoch=d['epoch'];after=time.time()
                    ack=None;recent.clear();acks.clear();cmd=None;hb=0
                    if watch is None:
                        watch=rospy.Subscriber(NS+'replanState',ReplanState,confirm,queue_size=1,buff_size=4194304)
                    print('WAIT_NEW',after,proc.pid,epoch,flush=True)
                if not all(p.get_num_connections() for p in (grid,body,target,trigger)):
                    write('candidate',None)
                    if time.time()-after>6:diag['reason']='connections_timeout';break
                    time.sleep(.03);continue
                b=odom(d['body']);t=odom(d['target']);body.publish(b);target.publish(t)
                if not sent:trigger.publish(PoseStamped(header=t.header,pose=t.pose.pose));sent=True
                if ack is None:
                    # Require planner-side proof of an observed target stamped AFTER recovery.
                    ack=next((a for a,s in tuple(acks) if after<s<=a<=time.time()),None)
                    if ack is not None:
                        watch.unregister();watch=None;print('ACK',time.time(),proc.pid,epoch,ack,flush=True)
                c=cmd;candidate=None
                m=next((t for t in reversed(tuple(recent)) if c and t.traj_id==c.trajectory_id),None)
                if ack and m and not m.hover and c.header.frame_id=='world' and m.start_time.to_sec()>=ack+.03:
                    pts=sample(m);p=[c.position.x,c.position.y,c.position.z]
                    fields=[x for v in (c.velocity,c.acceleration,c.jerk) for x in (v.x,v.y,v.z)]+[c.yaw_dot]+list(c.kx)+list(c.kv)
                    if pts and inside(p) and all(map(math.isfinite,fields+[c.yaw])):
                        start=m.start_time.to_sec()
                        candidate=dict(at=time.time(),epoch=epoch,task=task,worker=os.getpid(),pid=proc.pid,
                            after=after,ack=ack,start=start,end=start+sum(m.duration),id=m.traj_id,cmd_id=c.trajectory_id,
                            flag=c.trajectory_flag,cmd=c.header.stamp.to_sec(),hb=hb,fields=fields,p=p,yaw=c.yaw,hover=False,points=pts)
                        if last!=m.traj_id:count+=1;last=m.traj_id
                write('candidate',candidate)
                time.sleep(.02)
            else:diag=dict(at=time.time(),reason='shutdown' if rospy.is_shutdown() else 'process_exit')
        finally:
            write('candidate',None)
            if watch is not None:watch.unregister()
            diag.update(epoch=epoch,plans=count,pid=proc.pid,exit_before_signal=proc.poll(),input=d)
            print('RESET',epoch,count,json.dumps(diag,separators=(',',':')),flush=True)
            if not cleanup(proc,trigger):
                print("FAULT_LOCK",time.time(),proc.pid,"manual restart required",flush=True)
                while not rospy.is_shutdown():time.sleep(.25)
                return
            print('EXIT',time.time(),proc.pid,flush=True)

if __name__=='__main__':main()
