import unittest,time
from plan_io import imu_reason
class Timing(unittest.TestCase):
    def test_age(self):
        for ahead,rx,reason in [(0.005,0,None),(.011,0,"imu_future"),(-.31,0,"imu_stale"),(0,-.31,"imu_rx_stale"),(0,0,None),(float("nan"),0,"imu_invalid")]:
            self.assertEqual(imu_reason(dict(imu=10+ahead,imu_rx=10+rx),10),reason)
