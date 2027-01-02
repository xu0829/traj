import time, unittest
from guard import reject, lifecycle

class Tests(unittest.TestCase):
    def setUp(self):
        n=time.time(); self.n=n
        self.d=dict(at=n,epoch=4,task=1,state=n,arm=n,imu=n,imu_rx=n,body=[n]+[0]*10,target=[n]+[0]*10)
        self.c=dict(at=n,epoch=4,task=1,cmd=n,hb=n,after=n-.2,ack=n-.1,start=n-.05,end=n+1,id=3,cmd_id=3,flag=1,p=[0]*3,yaw=0,fields=[0]*16,hover=False)
    def test_valid(self): self.assertIsNone(reject(self.d,self.c))
    def test_closed(self):
        for x in (None,{},dict(self.d,blocked='CANCELLED'),dict(self.d,epoch=5),dict(self.d,task=2)):
            self.assertTrue(reject(x,self.c))
        for k in ('state','arm','imu','imu_rx','at'):
            for t in (self.n-3,self.n+1,float('nan')): self.assertTrue(reject(dict(self.d,**{k:t}),self.c))
        for k in ('target','body'): self.assertTrue(reject(dict(self.d,**{k:[self.n-.31]+[0]*10}),self.c))
    def test_old(self):
        for change in [dict(start=self.n-.15),dict(ack=self.n-1),dict(cmd_id=1),dict(hb=self.n-1),dict(at=self.n-1),dict(flag=0),dict(yaw=float('nan')),dict(fields=[float('inf')]),dict(hover=True),dict(end=self.n-.01)]:
            self.assertTrue(reject(self.d,dict(self.c,**change)),change)
    def test_hold(self):
        for reason in ('target_stale','TARGET_LOST'):
            self.assertEqual(lifecycle(reason,1.9),'hold');self.assertEqual(lifecycle(reason,2.01),'reset')
        for reason in ('CANCELLED','body_stale','imu_stale','exchange_stale','task_changed','no_epoch','bad'):
            self.assertEqual(lifecycle(reason,0),'reset')
        self.assertEqual(lifecycle(None,0),'run')
        self.assertEqual(lifecycle(None,2.1),'reset')
