"""Run with python3 test_fixed_only.py; no ROS hardware required."""
import unittest
from fusion import Fusion


class FixedOnlyTest(unittest.TestCase):
    def setUp(self):
        self.f = Fusion(arm=0j, fixed_only=True)

    def sample(self, i, quality=2, offset=0., valid=True, h=.015):
        t = i/10.
        f = self.f
        f.imu(t, 0.)
        z = f.vo(t, i*.01+0j, 0.)
        f.gps(t+.01, 0., (i*.01+offset)/111320, quality, h, valid)
        return z

    def test_float_cannot_align(self):
        for i in range(130):
            self.sample(i, 1)
        self.assertIsNone(self.f.origin)
        self.assertIsNone(self.f.align)
        self.assertEqual(self.f.mode, 'RGBD_ALIGNING')

    def test_transition(self):
        for i in range(130):
            self.sample(i)
        f = self.f
        self.assertIsNotNone(f.align)
        self.sample(130, offset=.04)
        self.assertAlmostEqual(f.p.real, 1.33)
        self.assertEqual(self.sample(131, 1, .08)[-1], 'RGBD_FIXED')
        self.assertAlmostEqual(f.twist.real, .1)
        for i in range(132, 134):
            self.assertEqual(self.sample(i, offset=.08)[-1], 'RGBD')
            self.assertAlmostEqual(f.p.real, i*.01+.03)
        self.sample(134, offset=.08)
        self.assertAlmostEqual(f.p.real, 1.34+.03+.75*.05)
        for i, kwargs in enumerate([dict(valid=False),dict(h=.2),dict(quality=0)],135):
            old = f.p
            self.sample(i, offset=.1, **kwargs)
            self.assertAlmostEqual(f.p, old+.01)
            self.assertEqual(f.streak, 0)

    def test_vo_loss(self):
        for i in range(130):
            self.sample(i)
        f = self.f
        f.lost(13.)
        old = f.p
        for q in (1, 2, 2, 2, 2):
            t = f.it+.1
            f.imu(t, 0.)
            self.assertIsNone(f.gps(t, 0., 1.35/111320, q, .01, True))
            self.assertEqual(f.p, old)


if __name__ == '__main__':
    unittest.main()
