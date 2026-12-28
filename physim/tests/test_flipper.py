import unittest
import tempfile
from pathlib import Path
import mujoco as mj
from physim.flipper import generate, OUT, ET


class Flipper(unittest.TestCase):
    def test_gripper(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'model.urdf'
            generate(p)
            self.assertEqual(p.read_bytes(),OUT.read_bytes())
        for g in ET.parse(OUT).iter('mesh'):
            self.assertTrue((OUT.parent/g.get('filename')).is_file())
        m=mj.MjModel.from_xml_path(str(OUT))
        d=mj.MjData(m)
        self.assertEqual(m.njnt,46)
        for gap in [.20,.21,.35,.388]:
            for side in ('left','right'):
                d.joint('jaw_'+side+'_joint').qpos[0]=gap/2-.09
            d.joint('reach_joint').qpos[0]=.521
            d.joint('drop_joint').qpos[0]=.145
            d.joint('wrist_joint').qpos[0]=1.57
            mj.mj_forward(m,d)
            l=d.body('jaw_left_link').xpos
            r=d.body('jaw_right_link').xpos
            self.assertAlmostEqual(l[1]-r[1],gap)
            self.assertAlmostEqual(l[2],-.021)
            self.assertAlmostEqual(l[0],.586)
