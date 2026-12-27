import math, unittest
from target_odom import convert

class AdapterTest(unittest.TestCase):
    def setUp(self):
        self.t=1000000000
        self.row=dict(health='READY',state='TRACKING',tracking_authorized=True,
                      target_valid=True,source='observed',kind='obs',result='accepted',
                      target=[1,0,3],velocity=[0,2,0],now=self.t,observation={'stamp':self.t-100000000},
                      anchor=[self.t,[2,3,4],[0,0,math.sqrt(.5),math.sqrt(.5)]])

    def test_pose_and_twist(self):
        stamp,p,v=convert(self.row,self.t,0)
        self.assertEqual(stamp,900000000)
        for a,b in zip(p+v,[2,4,7,-2,0,0]):self.assertAlmostEqual(a,b)

    def test_reject(self):
        for k,v in [('state','CANCELLED'),('source','predicted'),('health','RESET'),
                    ('target_valid',False),('tracking_authorized',False),('result','rejected'),
                    ('anchor',None),('anchor',[0,[0]*3,[0,0,0,1]]),('velocity',[0,0,math.nan]),
                    ('observation',{'stamp':self.t+1}),('observation',{'stamp':1})]:
            self.assertIsNone(convert(dict(self.row,**{k:v}),self.t,0),k)
        self.assertIsNone(convert(self.row,self.t,900000000))
        self.assertIsNone(convert(self.row,self.t+250000000,0))
