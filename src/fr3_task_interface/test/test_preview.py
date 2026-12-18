import copy
import contextlib
import importlib.util
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from fr3_task_interface.inventory import Inventory, InventoryError
from fr3_task_interface.preview import build_world, main


class PreviewTest(unittest.TestCase):
    def setUp(self):
        share = ROOT.parent / 'fr3_cooperative_control'
        def module(name):
            spec = importlib.util.spec_from_file_location(name, share / 'launch' / (name + '.py'))
            result = importlib.util.module_from_spec(spec);spec.loader.exec_module(result)
            return result
        compartment, layout = module('compartment_layout'), module('workcell_layout')
        self.cfg = layout.shelf_config(compartment.load_config(share), layout.U_CELL)
        self.parts = compartment.shelf_parts(self.cfg)
        self.inventory = Inventory(Inventory.initial_state('mixed'))

    def objects(self, world):
        return [m for m in world.findall('./world/model') if m.get('name').startswith(('s1r', 's2r'))]

    def test_geometry_and_bottoms_use_each_objects_height(self):
        world = build_world(self.inventory, self.cfg, self.parts)
        objects = self.objects(world)
        self.assertEqual(len(objects), 8)
        self.assertTrue(all(m.get('name').startswith('s1') for m in objects))
        for model in objects:
            key = model.get('name').split('_')[0]
            spec = self.inventory.data['objects'][self.inventory.data['cells'][key]['object_id']]
            row = int(key[3]);pose = list(map(float, model.findtext('pose').split()))
            bottom = pose[2] - spec['dimensions_m'][2] / 2
            self.assertAlmostEqual(bottom, list(reversed(self.cfg['floor_bottoms']))[row - 1] +
                                   self.cfg['board_thickness'] + 0.05)
            visual = model.find('./link/visual/geometry')
            if spec['shape'] == 'cylinder':
                self.assertAlmostEqual(float(visual.findtext('./cylinder/radius')), 0.02)
                self.assertAlmostEqual(float(visual.findtext('./cylinder/length')), 0.06)
            else:
                self.assertEqual(list(map(float, visual.findtext('./box/size').split())), spec['dimensions_m'])
            self.assertEqual(model.findtext('static'), 'true')

    def test_changed_plan_and_destination_occupancy_are_respected(self):
        self.inventory.set_object_definition('s1r1c1', 'prism60')
        task = self.inventory.prepare('s1r2c1', 's2r4c2')
        self.inventory.start(task['id'], 'test-scene')
        self.inventory.succeed(task['id'], 'test-scene', source_empty=True,
                               target_object_id=task['object_id'])
        before = copy.deepcopy(self.inventory.data)
        names = [m.get('name') for m in self.objects(build_world(self.inventory, self.cfg, self.parts))]
        self.assertIn('s1r1c1_cuboid', names)
        self.assertIn('s2r4c2_cylinder', names)
        self.assertNotIn('s1r2c1_cylinder', names)
        self.assertEqual(self.inventory.data, before)

    def test_dynamic_mode_has_inertia_friction_and_spawn_gap(self):
        dynamic = build_world(self.inventory, self.cfg, self.parts, dynamic=True)
        static = build_world(self.inventory, self.cfg, self.parts)
        statics = {m.get('name'): m for m in self.objects(static)}
        for model in self.objects(dynamic):
            self.assertEqual(model.findtext('static'), 'false')
            self.assertAlmostEqual(float(model.findtext('./link/inertial/mass')), 0.05)
            self.assertAlmostEqual(float(model.findtext('./link/collision/surface/friction/ode/mu')), 1)
            self.assertIsNotNone(model.find('plugin'))
            for axis in ('ixx', 'iyy', 'izz'):
                self.assertGreater(float(model.findtext('./link/inertial/inertia/' + axis)), 0)
            initial_z = float(model.findtext('pose').split()[2])
            static_z = float(statics[model.get('name')].findtext('pose').split()[2])
            self.assertAlmostEqual(initial_z - static_z, 0.001)
        for model in dynamic.findall('./world/model'):
            if model.get('name').startswith('shelf_'):
                self.assertEqual(model.findtext('static'), 'true')

    def test_unknown_or_oversized_objects_are_not_silently_drawn(self):
        task = self.inventory.prepare('s1r1c1', 's2r1c1')
        self.inventory.start(task['id'], 'test-scene')
        with self.assertRaises(InventoryError):build_world(self.inventory, self.cfg, self.parts)
        inv = Inventory();inv.data['objects']['cube_r1c1']['dimensions_m'] = [1, 1, 1]
        with self.assertRaises(InventoryError):build_world(inv, self.cfg, self.parts)

    def test_generate_only_preserves_input_and_existing_output(self):
        with tempfile.TemporaryDirectory() as temp:
            state = Path(temp) / 'state.json';out = Path(temp) / 'preview.sdf'
            state.write_text(json.dumps(self.inventory.data));original = state.read_bytes()
            with patch('fr3_task_interface.preview.load_layout', return_value=(self.cfg, self.parts)), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(main(['--state', str(state), '--out', str(out), '--generate-only']), 0)
                result = out.read_bytes()
                self.assertEqual(main(['--state', str(state), '--out', str(out), '--generate-only']), 2)
                self.assertEqual(out.read_bytes(), result)
            self.assertEqual(state.read_bytes(), original)


if __name__ == '__main__':
    unittest.main()
