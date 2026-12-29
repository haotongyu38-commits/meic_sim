import tempfile
import unittest
from pathlib import Path

from physim.tristar import ET, OUT, SOURCE, generate
from physim.tristar_trial import trial


class TriStarTest(unittest.TestCase):
    def test_preserved_assembly(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'br.urdf'
            generate(path)
            self.assertEqual(path.read_bytes(), OUT.read_bytes())
        old, new = ET.parse(SOURCE), ET.parse(OUT)
        for node in old.getroot():
            name = node.get('name')
            if name.startswith(('bank_', 'left_front_', 'right_front_', 'left_rear_', 'right_rear_')):
                continue
            if name == 'base_link':
                for child in list(node):
                    if child.find("geometry/box[@size='0.032 0.034 0.065']") is not None:
                        node.remove(child)
            target = new.find(f"{node.tag}[@name='{name}']")
            self.assertIsNotNone(target)
            self.assertEqual(ET.canonicalize(ET.tostring(node), strip_text=True),
                             ET.canonicalize(ET.tostring(target), strip_text=True), name)
        for mesh in new.iter('mesh'):
            self.assertTrue((OUT.parent/mesh.get('filename')).is_file())

    def test_ascent(self):
        for section, limit in [('entry', 9.3), ('upper', 5.)]:
            with self.subTest(section=section):
                result = trial(section)
                self.assertEqual(result['reason'], 'settled')
                self.assertLess(result['time_s'], limit)
                self.assertGreater(result['min_corner_N'], 5.)
                self.assertLess(result['peak_deg'], 5.)
                for axis in ("lift", "reach", "drop"):
                    self.assertLess(result["tool_peak_error"][axis], .0005)

    def test_outboard_stack(self):
        # Rotation about Y and vertical travel preserve each lateral interval.
        root = ET.parse(OUT)
        for corner in ('fl', 'fr', 'rl', 'rr'):
            y = 0.
            outer = .310
            for part in ('rail_'+corner, 'bank_'+corner, 'star_'+corner, 'tri_'+corner+'_wheel_0'):
                joint = root.find(f"joint[@name='{part}_joint']")
                y += abs(float(joint.find('origin').get('xyz').split()[1]))
                link = root.find(f"link[@name='{part}_link']")
                shape = link.findall('collision')[-1].find('geometry')[0]
                half = float(shape.get('length') if shape.tag == 'cylinder'
                             else shape.get('size').split()[1]) / 2
                self.assertGreaterEqual(y-half-outer, .00099)
                outer = y+half
            self.assertAlmostEqual(outer, .369)
