import unittest
from pathlib import Path
import yaml
from scripts.live_br import RAMP, ROOT, Panel, Window, BRStream, run_integrated, load_route
from physim.live_paths import plans


class DashboardTest(unittest.TestCase):
    def test_plans(self):
        for direction in ("up","down"):
            route=load_route(RAMP,direction,training=True)
            astar, terrain, center = plans(route)
            self.assertGreater(len(terrain),len(astar))
            self.assertAlmostEqual(astar[-1][2], center[-1][2],places=3)
            self.assertGreater(len(center),1)
        rviz = yaml.safe_load((ROOT/"config/br_live.rviz").read_text())
        displays=rviz["Visualization Manager"]["Displays"]
        topics={d["Topic"]["Value"] for d in displays if "Topic" in d}
        for name in ("astar","estimate","center","terrain","actual","scan"):
            self.assertIn("/meic/debug/"+name,topics)
        self.assertIn("/plan",topics)

    def test_controls(self):
        class Label:
            def set(self,text):
                self.text=text
        w=Window.__new__(Window)
        w.paused,w.step,w.play=True,False,Label()
        w.toggle()
        self.assertFalse(w.paused)
        w.once()
        self.assertTrue(w.paused and w.step)
        w.toggle()
        self.assertFalse(w.paused or w.step)

    def test_panel(self):
        panel=Panel(load_route(RAMP,"down",training=True))
        stream=BRStream(panel.receive)
        views=[]
        def capture(f):
            stream(f)
            if f["final"]:
                for mode in range(3):
                    panel.mode=mode
                    img=panel.draw(f,stream.ns)
                    self.assertEqual(img.size,(1280,800))
                    views.append(img.crop((20,120,805,520)).tobytes())
        try:
            run_integrated(world="competition",direction="down",route_config=RAMP,
                           record_every=1,record_callback=capture,max_time_s=.1)
        finally:
            panel.close()
            stream.close()
        self.assertEqual(panel.counts,dict(camera=3,lidar=2,imu=20))
        self.assertEqual(len(set(views)),3)

    def test_fresh_support_danger_and_expiry(self):
        import numpy as np
        from meic_livo.ramp import Terrain
        from physim.live_paths import support_points
        r=load_route(RAMP,"up",training=True)
        t=Terrain(r)
        pts=np.array([[*(r.origin[:2]+r.axes.T@[s,(j-3.5)*r.limit/4]),r.surface(s)]
                      for s in t.centres for j in range(8)])
        t.observe(1.,pts)
        self.assertEqual(t.check(1.,-.5,r.length/2),"unknown_support")
        t.observe(1.05,pts)
        self.assertFalse(t.check(1.05,-.5,r.length/2))
        w=t.diagnostics(1.05,-.5)
        self.assertTrue(np.all(np.array(w["cells"])==1))
        self.assertEqual(len(list(support_points(r,w))),8*len(w["s"]))
        stale=t.diagnostics(1.25,-.5)
        self.assertTrue(stale["stale"])
        self.assertTrue(np.all(np.array(stale["cells"])==0))
        pts[0,2]+=.2
        t.observe(1.26,pts)
        self.assertEqual(t.check(1.26,-.5,r.length/2),"step_drop_obstacle")
        self.assertEqual(t.diagnostics(1.26,-.5)["cells"][0][0],2)

    def test_inward_turn_only_on_flat_staging(self):
        from meic_livo.ramp import Ramp,Pose
        from unittest.mock import patch
        r=load_route(RAMP,"up",training=True)
        for phase,side_rate,yaw_rate,blocked in (
                ("ALIGN",-.015,-.085,False),("ALIGN",.015,-.085,True),
                ("ALIGN",-.015,.085,True),("TRACK",-.015,-.085,True)):
            ctrl=Ramp(r)
            ctrl.phase=phase
            ctrl.since=.8
            with patch.object(ctrl,"motion",return_value=(0.,side_rate,yaw_rate)), \
                 patch.object(ctrl.terrain,"check",return_value=""):
                ctrl.tick(1.,Pose(1.,-.5,.045,r.base_z,.045,0.,0.))
            self.assertEqual(ctrl.reason=="side_clearance",blocked)

    def test_recovery_and_rejection(self):
        from scripts.check_ramp_entry import run_case
        for direction,sign in (("up",1),("down",-1)):
            for offset,yaw in ((.045,.045),(.06,.08)):
                result=run_case(direction,offset*sign,yaw*sign)
                self.assertTrue(result["passed"],result)

    def test_group_one_obstacle_brakes_before_contact(self):
        for direction in ("up","down"):
            speeds=[]
            danger=[]
            def capture(f):
                speeds.append(f["speed"])
                block=f["model"].geom("lane_block").id
                self.assertFalse(any(block in c.geom for c in f["data"].contact))
                w=f["support_window"]
                if w and any(2 in row for row in w["cells"]):
                    danger.append(f["sim_t"])
            result=run_integrated(world="competition",direction=direction,route_config=RAMP,
                competition_visuals=False,ramp_block=True,debug_cells=True,
                record_callback=capture,record_every=1,max_time_s=9.)
            self.assertEqual(result["outcome"],"FAULT")
            self.assertEqual(result["reason"],"step_drop_obstacle")
            self.assertTrue(danger)
            self.assertGreater(max(speeds),.1)
            self.assertLess(speeds[-1],.01)
