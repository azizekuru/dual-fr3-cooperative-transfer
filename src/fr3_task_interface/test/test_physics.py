import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fr3_task_interface.objects import definition
from fr3_task_interface.physics import properties, pose_metrics


class PhysicsTest(unittest.TestCase):
    def test_homogeneous_inertias(self):
        cube = properties(definition('cube40'))['inertia_kg_m2']
        for value in cube:self.assertAlmostEqual(value, 0.00001333333333333333)
        cylinder = properties(definition('cylinder40'))['inertia_kg_m2']
        self.assertAlmostEqual(cylinder[0], 0.00002)
        self.assertAlmostEqual(cylinder[1], 0.00002)
        self.assertAlmostEqual(cylinder[2], 0.00001)
        prism = properties(definition('prism60'))['inertia_kg_m2']
        self.assertAlmostEqual(prism[0], 0.05*(0.04**2+0.035**2)/12)
        self.assertAlmostEqual(properties(definition('prism60'), mass_kg=0.1)['inertia_kg_m2'][0], 2*prism[0])

    def test_invalid_physical_inputs(self):
        for mass, friction in [(0, 1), (-1, 1), (True, 1), (0.05, -1), (float('nan'), 1), (0.05, float('inf'))]:
            with self.assertRaises(ValueError):properties(definition('cube40'), mass, friction)

    def test_cylinder_bottom_uses_circular_cross_section_when_tipped(self):
        spec = definition('cylinder40')
        upright = pose_metrics(spec, [0, 0, 0.53, 0, 0, 0, 1], [0, 0], 0.5)
        self.assertAlmostEqual(upright['bottom_gap_mm'], 0)
        half = math.sqrt(0.5)
        tipped = pose_metrics(spec, [0, 0, 0.52, half, 0, 0, half], [0, 0], 0.5)
        self.assertAlmostEqual(tipped['bottom_gap_mm'], 0)
        self.assertAlmostEqual(tipped['tilt_deg'], 90)
        with self.assertRaises(ValueError):pose_metrics(spec, [0, 0, 0.5, 0, 0, 0, 0], [0, 0], 0.5)


if __name__ == '__main__':unittest.main()
