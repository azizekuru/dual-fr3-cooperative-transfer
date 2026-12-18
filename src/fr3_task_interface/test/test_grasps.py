import copy
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fr3_task_interface.grasps import candidates, build_report, main
from fr3_task_interface.inventory import Inventory
from fr3_task_interface.objects import definition


class GraspTest(unittest.TestCase):
    def test_prism_has_both_widths_with_clearance_and_per_finger_units(self):
        options = candidates(definition('prism60'))
        self.assertEqual(len(options), 4)
        self.assertEqual({round(c['pregrasp_gap_m'], 6) for c in options}, {0.064, 0.044})
        for c in options:
            self.assertAlmostEqual(c['nominal_pregrasp_per_finger_m'] * 2, c['pregrasp_gap_m'])
            axis = 'xy'.index(c['closing_axis'])
            self.assertEqual(c['approach_direction'][axis], 0)
            self.assertAlmostEqual(c['contact_points_m'][1][axis] - c['contact_points_m'][0][axis],
                                   c['nominal_object_width_m'])
            self.assertIsNone(c['closing_command'])

    def test_cylinder_uses_diameter_and_marks_curved_contact(self):
        for c in candidates(definition('cylinder40')):
            self.assertAlmostEqual(c['nominal_object_width_m'], 0.04)
            self.assertAlmostEqual(c['pregrasp_gap_m'], 0.044)
            self.assertEqual(c['contact_surface'], 'curved')
            self.assertFalse(c['execution_enabled'])
            self.assertEqual(c['status'], 'not_validated')

    def test_clearance_is_included_in_width_rejection(self):
        obj = {'label': 'wide', 'shape': 'cuboid', 'dimensions_m': [0.08, 0.04, 0.035]}
        for c in candidates(obj):
            self.assertEqual(c['width_check'], 'reject' if c['closing_axis'] == 'x' else 'pass')
        self.assertEqual(candidates(obj, clearance_per_side_m=0)[0]['width_check'], 'pass')

    def test_report_preserves_inventory_and_does_not_claim_grasp_success(self):
        inv = Inventory(Inventory.initial_state('mixed'));before = copy.deepcopy(inv.data)
        report = build_report(inv)
        self.assertEqual(len(report['objects']), 8)
        self.assertEqual(inv.data, before)
        self.assertFalse(report['execution_enabled'])
        self.assertFalse(report['gripper_assumptions']['hardware_maximum_claimed'])
        cylinder = next(o for o in report['objects'] if o['definition']['shape'] == 'cylinder')
        self.assertEqual(cylinder['candidate_physics']['inertia_kg_m2'][2], 0.00001)

    def test_existing_state_and_output_cannot_be_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            state = Path(directory) / 'state.json';out = Path(directory) / 'report.json'
            state.write_text(json.dumps(Inventory().data));before = state.read_bytes()
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(main(['--state', str(state), '--out', str(out)]), 0)
                generated = out.read_bytes()
                self.assertEqual(main(['--state', str(state), '--out', str(out)]), 2)
                self.assertEqual(main(['--state', str(state), '--out', str(state)]), 2)
            self.assertEqual(state.read_bytes(), before)
            self.assertEqual(out.read_bytes(), generated)


if __name__ == '__main__':unittest.main()
