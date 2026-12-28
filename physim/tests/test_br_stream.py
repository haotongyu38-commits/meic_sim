from pathlib import Path
import sys
import unittest
import numpy as np
import yaml
from physim.br_stream import BRStream
from physim.integrated_loop import run_integrated

LIVO = Path(__file__).resolve().parents[2]/"meic_livo/ros/meic_livo"
sys.path.insert(0, str(LIVO))
from meic_livo.grid import Grid


class StreamTest(unittest.TestCase):
    def test_map(self):
        cfg = yaml.safe_load((LIVO/"config/meic.yaml").read_text())["mapper"]["ros__parameters"]
        g = Grid(**{k: cfg[k] for k in ("x_min","y_min","rows","cols","resolution",
                                         "z_edges","geometry_ttl_s","color_ttl_s")})
        self.assertEqual(g.shape, (6,224,224))
        points = np.array([[x,y,z] for x in (-5.5,5.5) for y in (-5.5,5.5)
                           for z in (.12,1.7,2.09)] + [[0,0,2.10]])
        self.assertEqual(g.cells_for(points)[0].tolist(), [True]*12+[False])
        self.assertNotEqual(g.id, Grid(-5.,-4.,160,200,.05,[.04,.2,.35,.7,1.05,1.45],8.,4.).id)

    def test_physics_stream(self):
        data = {name:[] for name in ("imu","lidar","camera","clock")}
        stream = BRStream(lambda kind, ns, p: data[kind].append((ns,p)))
        try:
            run_integrated(world="competition", max_time_s=.10, record_callback=stream,
                           record_every=1, route_config=LIVO/"config/ramp.nuwa_v4_field_red.yaml")
        finally:
            stream.close()
        self.assertEqual([len(data[k]) for k in ("imu","lidar","camera","clock")], [20,2,3,40])
        self.assertEqual([t for t,_ in data["camera"]],[35000000,67500000,100000000])
        for _,p in data["camera"]:
            self.assertEqual(set(p), {"rgb","depth_mm","K"})
            self.assertEqual(p["rgb"].shape, (480,848,3))
            self.assertEqual(p["depth_mm"].shape, (480,848))
            self.assertGreater(np.count_nonzero(p["depth_mm"]), 1000)
        for i,(ns,p) in enumerate(data["lidar"]):
            self.assertEqual(ns, 2500000+i*50000000)
            self.assertEqual(set(p), {"xyz","offset_ns"})
            self.assertEqual(p["xyz"].shape,(len(p["offset_ns"]),3))
            times = p["offset_ns"].astype(float)
            self.assertTrue((np.diff(times)>=0).all())
            self.assertGreater(len(np.unique(times)),10)
            self.assertLess(times.max(),50000000)
        for _,p in data["imu"]:
            self.assertEqual(set(p), {"accel","gyro"})
            self.assertTrue(np.isfinite(p["accel"]).all())

    def test_calibration(self):
        from scripts.br_livo_config import parameters
        cfg = parameters()["/**"]["ros__parameters"]
        ext = cfg["extrin_calib"]
        self.assertEqual(cfg["camera"]["width"],848)
        self.assertEqual(cfg["time_offset"]["img_time_offset"],0.)
        np.testing.assert_allclose(ext["extrinsic_T"], [.255,0.,.737])
        point = np.array(ext["Rcl"]).reshape(3,3) @ [1.045,0.,-.64] + ext["Pcl"]
        np.testing.assert_allclose(point, [0,0,1], atol=1e-9)
