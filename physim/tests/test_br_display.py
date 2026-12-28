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
