"""Run from repository root with python -m unittest FM_Auswahl_V5.test_pfadauswahl."""
import unittest
from pathlib import Path
import numpy as np
from FM_Auswahl_V5 import pfadauswahl as fm


class Selection(unittest.TestCase):
    def setUp(self):
        self.scan = np.full(1450, 5.)
        self.pkg = dict(goal=[1.5, 0], ranges_grid=self.scan)
        self.line = np.column_stack((np.arange(1, 16)*.1, np.zeros(15)))

    def test_recording(self):
        with np.load(Path(__file__).parent / "example.npz") as data:
            i = fm.waehle(data["paths"], dict(goal=data["goal"], ranges_grid=data["ranges"]))
            self.assertEqual(i, 8)
            self.assertEqual(sum(r["status"] == "OK" for r in fm.waehle.rows), 2)

    def test_ranking(self):
        self.assertEqual(fm.waehle([self.line[:9], self.line], self.pkg), 1)
        plan = fm.waehle.profile
        self.assertTrue(np.all(np.diff(plan["t"]) > 0))
        v = plan["v"]
        self.assertEqual(v[0], 0)
        self.assertEqual(v[-1], 0)
        a = np.diff(v*v)/(2*np.diff(plan["s"]))
        self.assertTrue(np.all((a <= fm.ACCEL+1e-8) & (a >= -fm.BRAKE-1e-8)))

    def test_blocked_and_reset(self):
        self.assertEqual(fm.waehle([self.line], self.pkg), 0)
        self.scan[1] = .8
        self.assertIsNone(fm.waehle([self.line], self.pkg))
        self.assertIsNone(fm.waehle.profile)
        self.assertIn("Kollision: 1", fm.waehle.info)

    def test_unknown(self):
        self.scan[:80] = np.inf
        self.assertIsNone(fm.waehle([self.line], self.pkg))
        self.assertIn("Unzureichende Sicht: 1", fm.waehle.info)
        self.scan[:] = np.inf
        self.assertIsNone(fm.waehle([self.line], self.pkg))

    def test_self_echo_and_invalid(self):
        self.scan[1] = .18
        self.assertEqual(fm.waehle([[[np.nan, 0]], -self.line, self.line], self.pkg), 2)

    def test_experimental(self):
        lim = fm.EXPERIMENTAL
        cap = fm.speed_limit(np.array([0., .668, -1., 1.]), lim.vmax, lim.wmax, lim.lateral)
        np.testing.assert_allclose(cap, [1.42, 970/(735/1.42)/(1+.48*.668), .95, .95])
        self.assertEqual(fm.waehle([self.line], self.pkg, limits=lim), 0)
        p = fm.waehle.profile
        self.assertAlmostEqual(p["v"].max(), 1.42)
        a = np.diff(p["v"]**2)/(2*np.diff(p["s"]))
        self.assertAlmostEqual(a.max(), 2.6)
        self.assertAlmostEqual(a.min(), -3.4)
        fm.waehle([self.line], self.pkg)
        self.assertAlmostEqual(fm.waehle.profile["v"].max(), .30)

    def test_yaw_reversal(self):
        x = np.linspace(0, 3, 61)
        path = np.column_stack((x, .20*np.sin(3*x)))
        s = np.r_[0., np.linalg.norm(np.diff(path, axis=0), axis=1).cumsum()]
        lim = fm.EXPERIMENTAL
        old = fm.profile(path, s, 0., lim._replace(yaw_accel=np.inf))
        self.assertGreater(abs(old["alpha"]).max(), 2.4)
        for initial in (0., .1):
            plan = fm.profile(path, s, initial, lim)
            self.assertAlmostEqual(plan["v"][0], initial)
            self.assertEqual(plan["v"][-1], 0.)
            alpha = np.diff(plan["omega"])/np.diff(plan["t"])
            self.assertLessEqual(abs(alpha).max(), 2.400001)
            a = np.diff(plan["v"]**2)/(2*np.diff(plan["s"]))
            self.assertTrue(np.all((a <= 2.600001) & (a >= -3.400001)))
        self.assertGreater(fm.profile(path, s, 0., lim)["t"][-1], old["t"][-1])

    def test_speed(self):
        self.pkg["v"] = .9
        self.assertIsNone(fm.waehle([self.line], self.pkg))
        k = np.linspace(-12, 12, 101)
        v = fm.speed_limit(k, 1.42)
        self.assertTrue(np.all(v*(1+.48*np.abs(k))*fm.RPM_PER_MPS <= 970.001))
        self.assertTrue(np.all(abs(v*k) <= .951))
        self.assertLess(v[0], v[50])
