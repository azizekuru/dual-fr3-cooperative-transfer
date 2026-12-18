import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fr3_task_interface.inventory import Inventory, InventoryError
from fr3_task_interface.objects import geometry, definition, validate_object
from fr3_task_interface.storage import StateStore


class ObjectsTest(unittest.TestCase):
    def test_mixed_plan_has_three_shapes_and_empty_destination(self):
        inv = Inventory(Inventory.initial_state('mixed'))
        self.assertEqual({o['shape'] for o in inv.data['objects'].values()}, {'cube', 'cuboid', 'cylinder'})
        self.assertEqual(len(inv.data['objects']), 8)
        self.assertTrue(all(c['state'] == 'empty' for k, c in inv.data['cells'].items() if k.startswith('s2')))

    def test_cylinder_uses_radius_not_diameter_for_geometry(self):
        self.assertEqual(geometry(definition('cylinder40')),
                         {'type': 'cylinder', 'radius_m': 0.02, 'height_m': 0.06, 'axis': 'z'})
        self.assertEqual(geometry(definition('prism60'))['size_m'], [0.06, 0.04, 0.035])

    def test_invalid_shapes_and_dimensions_are_rejected(self):
        for shape, dims in [('cube', [0.04, 0.05, 0.04]), ('cylinder', [0.04, 0.05, 0.06]),
                            ('sphere', [0.04] * 3), ('cuboid', [0, 0.04, 0.04]),
                            ('cuboid', [float('nan'), 0.04, 0.04])]:
            with self.assertRaises(ValueError):
                validate_object({'label': 'test', 'shape': shape, 'dimensions_m': dims})

    def test_reserved_object_cannot_change_and_free_object_can(self):
        inv = Inventory();task = inv.prepare('s1r3c1', 's2r2c1')
        before = copy.deepcopy(inv.data)
        with self.assertRaises(InventoryError):inv.set_object_definition('s1r3c1', 'cylinder40')
        self.assertEqual(inv.data, before)
        inv.set_object_definition('s1r1c2', 'prism60');inv.validate()
        self.assertEqual(inv.data['tasks'][0], task)
        self.assertEqual(inv.data['objects']['cube_r1c2']['shape'], 'cuboid')

    def test_existing_plan_is_not_replaced_by_new_profile(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'state.json'
            store = StateStore(path);store.update(lambda i: i.prepare('s1r3c1', 's2r2c1'))
            saved = path.read_bytes()
            with self.assertRaises(InventoryError):StateStore(path, 'mixed').read()
            self.assertEqual(path.read_bytes(), saved)

    def test_export_contains_shape_specific_unvalidated_object(self):
        with tempfile.TemporaryDirectory() as directory:
            store = StateStore(Path(directory) / 'state.json', 'mixed')
            store.update(lambda i: i.prepare('s1r2c1', 's2r4c2'))
            destination = Path(directory) / 'requests.json';store.export_requests(destination)
            payload = json.loads(destination.read_text())
            self.assertEqual(payload['protocol_version'], 2)
            self.assertFalse(payload['execution_enabled'])
            obj = payload['requests'][0]['object']
            self.assertEqual(obj['shape'], 'cylinder')
            self.assertEqual(obj['geometry']['radius_m'], 0.02)
            self.assertEqual(obj['grasp_validation'], 'not_validated')


if __name__ == '__main__':
    unittest.main()
