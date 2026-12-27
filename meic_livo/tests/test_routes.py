from dataclasses import replace
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
import yaml

from meic_livo.protocol import (BRAKE_OK, READY, LIFT_UP_OK, LIFT_DOWN_OK, HOLDING, ESTOP,
                                Drive, Flag, RUNNING, SUCCEEDED)
from meic_livo.ramp import Pose
from meic_livo.routes import Journey, load_plan
from meic_livo.stairs import Feedback, Stairs, StepsTerrain, load_steps

DIR = Path(__file__).resolve().parents[1]/"ros/meic_livo/config"
CFG = DIR/"stairs.example.yaml"
BITS = BRAKE_OK | READY | LIFT_UP_OK | LIFT_DOWN_OK


def support(route):
    s, y = np.meshgrid(StepsTerrain(route).rows+.15, np.linspace(-.32, .32, 5))
    s = s.ravel()
    xy = np.column_stack([s, y.ravel()]) @ route.axes + route.origin[:2]
    return np.column_stack([xy, route.surface(s)])


class StepsTests(unittest.TestCase):
    def test_reverse_survey_and_flags(self):
        for section, down_flag in (("upper", Flag.LEDGE_DOWN), ("entry", Flag.STAIRS_DOWN)):
            up = load_steps(CFG, section)
            down = load_steps(CFG, section, down=True, training=True)
            self.assertEqual(down.flag, down_flag)
            self.assertAlmostEqual(up.origin[2], down.goal_z)
            self.assertAlmostEqual(down.origin[2], up.goal_z)
            np.testing.assert_allclose(down.axes, -up.axes, atol=1e-8)
            for s in np.arange(-.15, up.run+.25, .30):
                self.assertAlmostEqual(up.surface(s), down.surface(up.run-s))
            self.assertAlmostEqual(down.path()[-1][2], down.goal_z)

    def test_live_and_descent_interlocks(self):
        with self.assertRaises(ValueError):
            load_steps(CFG, "entry", down=True)
        with self.assertRaises(ValueError):
            load_steps(CFG, "upper", live=True)
        with tempfile.TemporaryDirectory() as d:
            data = yaml.safe_load(CFG.read_text())
            data.update(surveyed=True, mechanism_verified=True)
            path = Path(d)/"route.yaml"
            path.write_text(yaml.safe_dump(data))
            self.assertEqual(load_steps(path, "upper", live=True).flag, Flag.LEDGE)
            with self.assertRaises(ValueError):
                load_steps(path, "upper", live=True, down=True)
            data["descent_verified"] = True
            path.write_text(yaml.safe_dump(data))
            self.assertTrue(load_steps(path, "upper", live=True, down=True).down)

    def test_missing_last_rise_invalid_geometry_and_blind_side(self):
        r = load_steps(CFG, "entry")
        for changes in [dict(surfaces=r.surfaces[:-1]), dict(uncertainty=math.nan), dict(breadth=.82),
                        dict(trigger=.30), dict(down_speed=-.1)]:
            with self.assertRaises(ValueError):
                replace(r, **changes)
        full = support(r)
        t = StepsTerrain(r)
        for ts in (1.,1.05):
            t.observe(ts, full[:-1])
        self.assertEqual(t.risk(1.06, -1., True), "missing_tread_or_landing")
        t.observe(1.1, full)
        t.observe(1.1, full)
        self.assertEqual(t.risk(1.11, -1., True), "missing_tread_or_landing")
        t.observe(1.15, full)
        self.assertFalse(t.risk(1.16, -1., True))
        t.observe(1.2, np.vstack([full, full[-1]+[0.,0.,-.15]]))
        self.assertEqual(t.risk(1.21, -1., True), "unexpected_surface")

    def test_zero_speed_request_and_wrong_echo_lock(self):
        r = load_steps(CFG, "entry")
        c = Stairs(r)
        s = -r.staging
        for k in range(500):
            now = 1.+.02*k
            c.terrain.observe(now, support(r))
            p = Pose(now, s, 0., r.base_z, 0., 0., 0.)
            out = c.tick(now, p, Feedback(now))
            s += out.vx*.02
            if c.phase == "REQUEST":
                break
        self.assertEqual(out, Drive(flag=Flag.STAIRS))
        self.assertAlmostEqual(s, -r.trigger, delta=.012)
        for i, flag in enumerate([Flag.LEDGE, Flag.STAIRS],1):
            t = now+.02*i
            self.assertEqual(c.tick(t, replace(p,stamp=t), Feedback(t, RUNNING,flag)), Drive())
            self.assertEqual((c.phase,c.reason), ("FAULT","unexpected_ack"))

    def test_confirmation_requires_position_height_and_rear_clearance(self):
        r = load_steps(CFG, "upper")
        for s, dz, pitch in [(.15, 0, 0), (.49, -.15, 0), (.49, 0, .10)]:
            c = Stairs(r)
            c.phase, c.since, c.ack_at, c.progress_at = "CROSS", 1., 2., 2.
            c.terrain.observe(2.95, support(r))
            p = Pose(3.,s,0.,r.base_z+r.goal_z+dz,0.,pitch,0.)
            self.assertEqual(c.tick(3.,p,Feedback(3.,SUCCEEDED,r.flag)),Drive())
            self.assertEqual(c.phase, "FAULT")


class PolicyTests(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.path = Path(root.name)/"routes.yaml"
        self.cfg = yaml.safe_load((DIR/"routes.example.yaml").read_text())
        for key in ("ramp_file","stairs_file"):
            self.cfg[key] = str(DIR/self.cfg[key])

    def plan(self, **kw):
        self.path.write_text(yaml.safe_dump(dict(self.cfg, **kw)))
        return load_plan(self.path)

    def test_no_disconnected_floors_match_return_or_implicit_policy(self):
        for kw in [dict(itinerary=["entry_down"]), dict(itinerary=["entry_up","entry_up"]),
                   dict(itinerary=[]), dict(profile="demo"), dict(policy="automatic")]:
            with self.assertRaises(ValueError):
                self.plan(**kw)
        self.plan(itinerary=["entry_up","upper_up","upper_down"])
        with self.assertRaises(ValueError):
            load_plan(self.path,live=True)

    def test_modes_and_missing_capability(self):
        for policy, up, down in [("ramp_first","ramp","ramp"),("stairs_first","stairs","stairs"),
                                 ("ramp_up_stairs_down","ramp","stairs"),("stairs_up_ramp_down","stairs","ramp")]:
            plan = self.plan(profile="training",policy=policy,itinerary=["entry_up","entry_down"])
            self.assertEqual([o[0].name for o in plan.choices], [up,down])
            j = Journey(plan)
            j.tick(1,None,Feedback(1),READY|BRAKE_OK)
            if policy == "stairs_up_ramp_down":
                self.assertEqual(j.phase,"FAULT")
            else:
                self.assertEqual((j.phase,j.option.name), ("GOAL","ramp"))

    def test_retry_requires_rest_and_stale_goal_cannot_switch_route(self):
        j = Journey(self.plan())
        j.tick(1.,None,Feedback(1.),BITS)
        token = j.sent()
        self.assertFalse(j.accepted(token,False,1.))
        for i in range(1,40):
            now = 1.+i*.02
            j.tick(now,Pose(now,-.51,0.,.12,0.,0.,0.),Feedback(now),BITS)
        self.assertEqual((j.phase,j.option.name),("GOAL","stairs"))
        new = j.sent()
        self.assertFalse(j.accepted(token,True,now))
        j.accepted(new,True,now)
        j.arrived(token,"success",now)
        self.assertEqual(j.phase,"NAV")
        j.arrived(new,"cancelled",now)
        self.assertEqual(j.phase,"FAULT")

    def test_nav2_may_not_drive_over_edge_or_turn_after_handover(self):
        j = Journey(self.plan())
        j.tick(1,None,Feedback(1.),BITS)
        token = j.sent()
        j.accepted(token,True,1.)
        p = Pose(1.02,-.41,0.,.12,0.,0.,0.)
        self.assertEqual(j.tick(1.02,p,Feedback(1.02),BITS,Drive(.23,0.,Flag.DRIVE)),Drive())
        self.assertEqual(j.reason,"nav_edge_guard")
        j.arrived(token,"success",1.03)
        self.assertEqual(j.phase,"FAULT")

    def test_no_fallback_after_commit_or_estop(self):
        for bits in (BITS, BITS|ESTOP):
            j = Journey(self.plan())
            j.tick(1,None,Feedback(1.),BITS)
            j.phase, j.controller.phase = "SEGMENT", "TRACK"
            p = Pose(1.02,1.,0.,.29,0.,.17,0.)
            self.assertEqual(j.tick(1.02,p,Feedback(1.02),bits), Drive())
            self.assertEqual(j.phase,"FAULT")
            self.assertEqual(j.token,1)

    def test_cargo_gate_and_no_down_without_lowering_capability(self):
        for bits in [BITS|HOLDING, BITS & ~LIFT_DOWN_OK]:
            j = Journey(self.plan(itinerary=["upper_down"]))
            j.tick(1.,None,Feedback(1.),bits)
            self.assertEqual(j.phase,"FAULT")
        j = Journey(self.plan(itinerary=["upper_down"], loaded_upper_verified=True))
        j.tick(1.,None,Feedback(1.),BITS|HOLDING)
        self.assertEqual(j.phase,"GOAL")
