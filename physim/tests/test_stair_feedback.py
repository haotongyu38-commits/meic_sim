import unittest
import numpy as np
from physim.stair_feedback import depth_range, simulate_depth
from physim.tristar_trial import trial
from scripts.capture_b132_contract import valid_stamp


class FeedbackTest(unittest.TestCase):
    def test_depth_gate(self):
        k=[48,48,53,30]
        mount=[.3,0,.18]
        flat=np.full((60,106),.265)
        self.assertAlmostEqual(depth_range(flat,k,mount,'upper'),.565)
        self.assertIsNone(depth_range(flat,k,mount,'entry'))
        self.assertIsNone(depth_range(flat*float('nan'),k,mount,'upper'))
        self.assertIsNone(depth_range(flat+np.arange(106)*.001,k,mount,'upper'))

    def test_no_blind_launch(self):
        def blank(m,d):
            depth,k,p=simulate_depth(m,d)
            depth[:]=np.nan
            return depth,k,p
        self.assertEqual(trial('entry',depth_sensor=blank)['reason'],'depth_rejected')
        def dropout(m,d):
            return blank(m,d) if d.time>.09 else simulate_depth(m,d)
        self.assertEqual(trial('upper',initial_s=.585,depth_sensor=dropout)['reason'],'depth_lost')

    def test_sensor_feedback(self):
        r=trial('upper',initial_s=.585)
        self.assertEqual(r['reason'],'settled')
        self.assertAlmostEqual(r['measured_m'],.585,places=3)
        self.assertGreater(r['depth_frames'],12)
        self.assertLess(r['odom_peak_error_m'],.010)

    def test_stamp(self):
        self.assertTrue(valid_stamp(900000000,1000000000,0))
        for stamp in (0,400000000,1000000001,900000000):
            self.assertFalse(valid_stamp(stamp,1000000000,900000000))
