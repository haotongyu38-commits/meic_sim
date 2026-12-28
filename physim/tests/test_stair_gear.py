import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from physim.stair_gear import generate, URDF, SOURCE, NAMES, STROKE
from physim.stair_trial import compile_model, run, sequence


class StairGearTest(unittest.TestCase):
    def test_model(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'gear.urdf'
            generate(path)
            self.assertEqual(path.read_bytes(),URDF.read_bytes())
        r=ET.parse(URDF)
        self.assertEqual([n.attrib for n in r.iter('mesh')],[n.attrib for n in ET.parse(SOURCE).iter('mesh')])
        for n in r.iter('mesh'):
            self.assertTrue((URDF.parent/n.get('filename')).is_file())
        model=compile_model()
        self.assertEqual(model.neq,0)
        self.assertEqual(model.jnt_type[0],mj.mjtJoint.mjJNT_FREE)
        self.assertFalse(model.body_gravcomp.any())
        for name in NAMES:
            j=model.joint(name+'_joint')
            np.testing.assert_allclose(j.range,[0,STROKE])
            np.testing.assert_allclose(model.jnt_actfrcrange[j.id],[-500,500])

    def test_clearance(self):
        m=compile_model()
        d=mj.MjData(m)
        # Check ram, screw, hub and roller against the carriage guides and
        # existing base at 5 mm intervals. Test kinematics only, not dynamics.
        moving=[g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith('jack_')]
        fixed=list(np.flatnonzero(m.geom_bodyid==m.body('base_link').id))
        for v in np.linspace(0.,STROKE,91):
            for n in NAMES:
                d.joint(n+'_joint').qpos[0]=v
            mj.mj_forward(m,d)
            for g in moving:
                for f in fixed:
                    if np.linalg.norm(d.geom_xpos[g]-d.geom_xpos[f])>m.geom_rbound[g]+m.geom_rbound[f]:
                        continue
                    self.assertGreaterEqual(mj.mj_geomDistance(m,d,g,f,.01,None),-1e-6,(v,g,f))

    def test_climb(self):
        def inspect(m,d,phase,loads,z):
            self.assertFalse(d.qfrc_applied.any())
            self.assertFalse(d.xfrc_applied.any())
        for section,handoffs in (('entry',10),('upper',4)):
            report=run(section,observer=inspect)
            self.assertTrue(report['success'],report['reason'])
            self.assertGreaterEqual(report['min_loaded_wheels'],4)
            self.assertEqual(report['handovers'],handoffs)
            self.assertLess(report['max_tilt_deg'],2.)
            self.assertGreater(min(report['final_loads_N'][8:]),5.)
