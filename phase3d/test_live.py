import unittest
from live import Live, MS

class Test(unittest.TestCase):
    def setUp(self):
        self.l=Live()
        self.t=10000*MS
    def step(self,cmd='',obs=True,anchor=True):
        self.t+=100*MS
        l=self.l
        l.armed=(False,self.t)
        l.odom=(self.t,[2,0,0],0.)
        if anchor:l.anchor=(self.t,[1,0,0],[0,0,0,1])
        if obs:l.frames=[(self.t-45*MS,[2,0,0],[0,0,0])]
        return l.step(self.t,cmd)[-1][1]
    def lock(self):
        self.step('r')
        for i in range(14):r=self.step()
        self.assertTrue(r['tracking_authorized'])
        self.assertEqual(r['body'],[1,0,0])
    def test_shadow(self):
        self.assertEqual(self.step('r',anchor=False)['state'],'IDLE')
        self.lock()
        for i in range(36):r=self.step(obs=False)
        self.assertEqual(r['state'],'WAIT_MANUAL')
        for i in range(8):self.assertFalse(self.step()['tracking_authorized'])
        self.step('a')
        for i in range(14):r=self.step()
        self.assertTrue(r['tracking_authorized'])
        self.assertEqual(self.step('c')['state'],'CANCELLED')
    def test_stale(self):
        self.lock()
        for i in range(4):r=self.step(anchor=False)
        self.assertEqual(r['state'],'INVALIDATED')
    def test_restart(self):
        self.lock();self.l.reset=True
        self.assertEqual(self.step()['state'],'INVALIDATED')
    def test_join(self):
        for k in ('predicted','velocity','raw','map'):self.l.join(k,self.t,[1,0,0])
        self.assertFalse(self.l.frames)
        self.l.join('filtered',self.t+1,[1,0,0]);self.assertFalse(self.l.frames)
        for k in ('velocity','raw','map'):self.l.join(k,self.t+1,[1,0,0])
        self.assertEqual(len(self.l.frames),1)
