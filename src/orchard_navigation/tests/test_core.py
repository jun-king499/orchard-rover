import math
import unittest
from rover_navigation.core import ackermann,parse_telemetry,Watchdog

class CoreTests(unittest.TestCase):
    def calc(self,v,w,max_rpm=20):return ackermann(v,w,1.,1.1,.13,47.73,max_rpm,.12,1.1)
    def test_straight(self):
        rpm,steer=self.calc(.12,0)
        self.assertTrue(all(abs(v-.12*60/(2*math.pi*.13))<1e-9 for v in rpm))
        self.assertEqual(steer,[0]*4)
    def test_turn_has_consistent_twist(self):
        rpm,steer=self.calc(.12,.08)
        self.assertGreater(steer[0],steer[1]);self.assertLess(steer[2],0)
        ml,mr=[rpm[i]*2*math.pi*.13/60 for i in (2,3)]
        self.assertAlmostEqual((mr+ml)/2,.12);self.assertAlmostEqual(mr-ml,.08)
    def test_limit_and_right_mirror(self):
        left,a=self.calc(.12,2);right,b=self.calc(.12,-2)
        self.assertLessEqual(max(map(abs,a)),47.73)
        self.assertAlmostEqual(left[0],right[1]);self.assertAlmostEqual(a[0],-b[1])
    def test_rpm_scaling_preserves_ratios(self):
        rpm,_=self.calc(.12,.08);slow,_=self.calc(.12,.08,max_rpm=2)
        self.assertAlmostEqual(max(slow),2)
        for r,s in zip(rpm,slow):self.assertAlmostEqual(s/r,slow[0]/rpm[0])
    def test_pivot_reverse_suppressed(self):
        self.assertEqual(self.calc(0,.1)[0],[0]*6)
        self.assertEqual(self.calc(-.1,.1)[0],[0]*6)
    def test_nonfinite_rejected(self):
        with self.assertRaises(ValueError):self.calc(float('nan'),0)
    def test_parser(self):
        self.assertEqual(parse_telemetry('T 123 V 1 2 3 4 5 6 S 1 2 3 4 E 1')[0],[1,2,3,4,5,6])
        for s in ('T V 1 S 0 E 1','T 0 V nan 2 3 4 5 6 S 1 2 3 4 E 1','junk'):
            self.assertIsNone(parse_telemetry(s))
    def test_watchdog_enable_stop_rearm(self):
        w=Watchdog(.5);w.command(1)
        self.assertTrue(w.arm(True,True));self.assertFalse(w.step(1.1,True)) # old command invalidated
        w.command(1.2);self.assertTrue(w.step(1.3,True))
        self.assertFalse(w.step(1.8,True));self.assertFalse(w.armed)
        w.command(1.9);self.assertFalse(w.step(2,True))
        self.assertTrue(w.arm(True,True));w.command(2.1)
        self.assertFalse(w.step(2.2,False));self.assertFalse(w.armed)
        self.assertFalse(w.arm(True,False))
    def test_disable_cannot_replay_command(self):
        w=Watchdog();w.arm(True,True);w.command(0);self.assertTrue(w.step(.1,True))
        w.arm(False,True);self.assertFalse(w.step(.2,True))
        w.arm(True,True);self.assertFalse(w.step(.3,True))

if __name__=='__main__':unittest.main()
