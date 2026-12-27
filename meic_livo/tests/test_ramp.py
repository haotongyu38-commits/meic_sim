from dataclasses import replace
import math
from pathlib import Path
import unittest

import numpy as np

from meic_livo.ramp import Pose, Ramp, Terrain, ZERO, load_route

CONFIG = Path(__file__).resolve().parents[1]/"ros/meic_livo/config/ramp.example.yaml"


def road(route):
    grid = Terrain(route)
    s, y = np.meshgrid(grid.centres, (np.arange(8)-3.5)*route.limit/4)
    xy = route.origin[:2] + np.column_stack((s.ravel(), y.ravel())) @ route.axes
    return np.column_stack((xy, route.surface(s.ravel())))


class RampTests(unittest.TestCase):
    def setUp(self):
        self.r = load_route(CONFIG, "up")
        self.xyz = road(self.r)

    def test_match_and_hardware_gates(self):
        with self.assertRaises(ValueError):
            load_route(CONFIG, "down")
        for direction in ("up", "down"):
            with self.assertRaises(ValueError):
                load_route(CONFIG, direction, training=True, live=True)
        for values in [dict(width=.65), dict(breadth=.79), dict(uncertainty=0),
                       dict(brake_mps2=0.), dict(length=.95), dict(base_z=math.nan),
                       dict(top=[0., 0., .60]), dict(down_mps=.4)]:
            with self.assertRaises(ValueError):
                replace(self.r, **values)

    def test_survey_reversal_at_nonzero_heading_and_origin(self):
        r = replace(self.r, bottom=[1., 2., .1], top=[1., 5.5, .7], down=True)
        p = r.pose(5., np.array([1.04, 5.0, .72]), np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]]))
        self.assertAlmostEqual(p.s, .50)
        self.assertAlmostEqual(p.y, .04)
        self.assertAlmostEqual(p.yaw, 0.)
        self.assertAlmostEqual(r.surface(.5), .7-.6*.5/3.5)
        g = Terrain(r)
        g.observe(4.9, road(r))
        g.observe(4.95, road(r))
        self.assertEqual(g.check(5., p.s, .31), "")

    def test_no_survey_fallback_or_duplicate_refresh(self):
        t = Terrain(self.r)
        t.observe(4.90, self.xyz)
        t.observe(4.90, self.xyz)
        self.assertEqual(t.check(5., 1., .31), "unknown_support")
        t.observe(4.95, self.xyz)
        self.assertEqual(t.check(5., 1., .31), "")
        t.observe(5., np.empty((0, 3)))
        self.assertEqual(t.check(5.13, 1., .31), "cloud_timeout")
        t.observe(5.4, self.xyz[self.xyz[:, 1] > 0])
        self.assertEqual(t.check(5.41, 1., .31), "unknown_support")
        t.observe(5.41, self.xyz[self.xyz[:, 1] > 0])
        self.assertEqual(t.check(5.42, 1., .31), "unknown_support")

    def test_obstacle_or_drop_cannot_average_into_support(self):
        for delta in [-.2, .12]:
            t = Terrain(self.r)
            t.observe(4.9, self.xyz)
            t.observe(4.95, np.vstack([self.xyz, [1.52, .20, self.r.surface(1.52)+delta]]))
            self.assertEqual(t.check(5., 1., .31), "step_drop_obstacle")
        t = Terrain(self.r)
        t.observe(4.90, self.xyz)
        t.observe(4.95, np.vstack([self.xyz, [-.07, .02, .09]]))
        self.assertEqual(t.check(5., -.5, .31), "step_drop_obstacle")

    def test_step_and_cross_slope_even_within_height_tolerance(self):
        for axis, reason in [(1, "cross_slope"), (0, "abrupt_grade")]:
            t = Terrain(self.r)
            surf = self.xyz.copy()
            surf[:, 2] += np.where(surf[:, axis] > (0 if axis == 1 else 1.6), .03, -.03)
            t.observe(4.9, surf)
            t.observe(4.95, surf)
            self.assertEqual(t.check(5., 1., .31), reason)

    def started(self):
        c = Ramp(self.r)
        for k in range(42):
            now = 10.+k*.02
            if k % 3 == 0:
                c.terrain.observe(now, self.xyz)
            p = Pose(now, -.51, 0., .12, 0., 0., 0.)
            cmd = c.tick(now, p)
        self.assertEqual(c.phase, "TRACK")
        self.assertGreater(cmd[0], 0.)
        return c, now, p

    def test_fault_latches_with_fresh_inputs(self):
        for fault in ("ready", "tf", "roll", "jump", "age", "invalid", "backward"):
            c, now, p = self.started()
            q = replace(p, stamp=now+.02)
            data = {"tf": None, "roll": replace(q, roll=-.15), "jump": replace(q, s=-.22),
                    "age": replace(q, stamp=now-.5), "invalid": replace(q, y=math.nan)}
            self.assertEqual(c.tick(now + (-.1 if fault == "backward" else .02),
                                    data.get(fault, q), fault != "ready"), ZERO)
            self.assertEqual(c.phase, "FAULT")
            for i in range(1, 55):
                stamp = now + .02*(i+1)
                c.terrain.observe(stamp, self.xyz)
                self.assertEqual(c.tick(stamp, replace(p, stamp=stamp)), ZERO)
                self.assertEqual(c.phase, "FAULT")

    def test_vehicle_not_centroid_and_terminal_end(self):
        for s, y, yaw, code in [(-.51, .075, .10, "side_clearance"),
                                (4.13, 0., 0., "end_clearance")]:
            c = Ramp(self.r)
            c.phase, c.since = "TRACK", 9.
            c.terrain.observe(9.90, self.xyz)
            c.terrain.observe(9.95, self.xyz)
            p = Pose(10., s, y, self.r.surface(s)+.12, yaw, 0., 0.)
            self.assertEqual(c.tick(10., p), ZERO)
            self.assertEqual(c.reason, code)

    def test_no_start_on_slope_or_opposite_heading(self):
        for s, yaw in [(1., 0.), (-.50, math.pi)]:
            c = Ramp(self.r)
            self.assertEqual(c.tick(10., Pose(9.99, s, 0., .12, yaw, 0., 0.)), ZERO)
            self.assertEqual(c.reason, "outside_staging_pose")
