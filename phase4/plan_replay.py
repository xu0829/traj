"""Stationary bench fixture from captured TF and target; no live ROS."""
import csv,time,math
from plan_io import write,read
with open('/record/phase4/target_world.csv') as f:
    row=next(csv.reader(f)); stamp=int(row[0])/1e9
with open('/record/phase2/tf.csv') as f:
    b=min((r for r in csv.DictReader(f) if r['parent']=='world' and r['child']=='body'),key=lambda r:abs(float(r['stamp'])-stamp))
body=[float(b[k]) for k in ('x','y','z')]+[0]*3+[float(b[k]) for k in ('qx','qy','qz','qw')]
target=list(map(float,row[1:]))+[0,0,0,1]
for epoch in (1,2):
    start=time.time(); seen=set()
    while time.time()-start<16:
        now=time.time(); write('input',dict(epoch=epoch,at=now,body=[now]+body,target=[now]+target))
        r=read('result')
        if r and r['epoch']==epoch and not r['hover']:
            pts=r['points'];seen.add(r['id'])
            if len(seen)==1: print('curve',epoch,len(pts),pts[0],pts[-1],r['p'],r['yaw'],flush=True)
            assert len(pts)>2 and math.dist(pts[0],pts[-1])>.1
            if len(seen)>=3:break
        time.sleep(.04)
    write('input',None);time.sleep(.4)
    assert len(seen)>=3 and read('result') is None,seen
    print('PASS trajectory, sampling and reset',epoch)
