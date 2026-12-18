"""Exact dimensions, inertia, contact sensor preservation and support-height regression."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'launch'))
from prism_scene import prism_model, source_center, source_front, carry_parameters, shelf_hold_parameters, legacy_module
from ament_index_python.packages import get_package_share_directory
from prism_identity import object_binding


class SceneTests(unittest.TestCase):
    def test_object_names_keep_legacy_and_separate_prefix_collisions(self):
        legacy = object_binding()
        self.assertEqual(legacy['object_pose_topic'], '/target_box/pose')
        self.assertEqual(legacy['object_contact_topic'], '/placement/box_contacts')
        a, b = object_binding('prism_a'), object_binding('prism_a2')
        for key in a:
            self.assertNotEqual(a[key], b[key])
        template = Path(get_package_share_directory('franka_gazebo_bringup')) / 'models/target_box/model.sdf'
        self.assertEqual(prism_model(template, 'prism_a').find('model').get('name'), 'prism_a')
        for invalid in ('', '../object', 'prism::link', '1prism', 'with space', 'fr3_duo_gazebo', 'a'*65):
            with self.assertRaises(ValueError):
                object_binding(invalid)
    def test_right_shelf_front_is_outside_and_above_selected_board(self):
        legacy = legacy_module()
        cfg = legacy.workcell_layout.shelf_config(
            legacy.compartment.load_config(get_package_share_directory('fr3_cooperative_control')),
            legacy.workcell_layout.U_CELL)
        p = shelf_hold_parameters(cfg, 3, 1)
        for actual, expected in zip(p['right_shelf_target'], [-.1425, .55, .5425]):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(p['right_shelf_front_y']-p['right_shelf_target'][1], .30)
        self.assertEqual(p['right_support_collision'], 'shelf_2_prototype_1_collision')
        self.assertAlmostEqual(p['right_shelf_target'][2]-.035/2-p['right_shelf_surface'], .04)
        cylinder = shelf_hold_parameters(cfg, 3, 1, height=.06)
        self.assertEqual(cylinder['right_support_collision'], p['right_support_collision'])
        self.assertAlmostEqual(cylinder['right_shelf_target'][2]-.06/2-p['right_shelf_surface'], .04)
        self.assertGreater(shelf_hold_parameters(cfg, 1, 2)['right_shelf_target'][2], p['right_shelf_target'][2])
        with self.assertRaises(ValueError):
            shelf_hold_parameters(cfg, 3, 3)

    def test_table_target_accounts_for_pedestal(self):
        xml = '''<robot name="fixture">
          <link name="table_link">
            <collision><origin xyz="0 0 0.58"/><geometry><box size="0.5 0.4 0.04"/></geometry></collision>
            <collision><origin xyz="0 0 0.64"/><geometry><box size="0.06 0.06 0.08"/></geometry></collision>
          </link><joint name="table_joint"><parent link="world"/><child link="table_link"/><origin xyz="0 0 0"/></joint>
          <link name="shelf_1_link"><collision><geometry><box size="0.6 0.38 0.025"/></geometry></collision></link>
          <joint name="shelf_1_joint"><child link="shelf_1_link"/><origin xyz="0 -1.04 0"/></joint>
          <link name="shelf_2_link"><collision><geometry><box size="0.6 0.38 0.025"/></geometry></collision></link>
          <joint name="shelf_2_joint"><child link="shelf_2_link"/><origin xyz="0 1.04 0"/></joint>
        </robot>'''
        p = carry_parameters(legacy_module(), xml, {'handoff_x': 0., 'handoff_y': 0.})
        self.assertEqual(p['carry_table_size'], [.5, .4, .04])
        self.assertAlmostEqual(p['carry_target'][1], -.15)
        self.assertAlmostEqual(p['carry_target'][2]-.035/2-.68, .12)
        self.assertAlmostEqual(p['place_surface'], .68)
        self.assertAlmostEqual(p['place_center'][2], .6975)
        self.assertEqual(p['place_support_size'], [.06, .06, .08])
        self.assertEqual(len(p['carry_environment_boxes']), 24)
        cylinder = carry_parameters(legacy_module(), xml, {'handoff_x': 0.}, height=.06)
        self.assertAlmostEqual(cylinder['place_center'][2] - .03, p['place_surface'])
        self.assertAlmostEqual(cylinder['carry_target'][2] - .03 - p['place_surface'], .12)

    def test_exact_model_and_sensor(self):
        template = Path(get_package_share_directory('franka_gazebo_bringup')) / 'models/target_box/model.sdf'
        r = prism_model(template)
        sizes = r.findall('.//geometry/box/size')
        self.assertEqual(len(sizes), 2)
        for size in sizes:
            self.assertEqual([float(v) for v in size.text.split()], [.06, .04, .035])
        self.assertEqual(r.find('.//model').get('name'), 'target_box')
        self.assertEqual(r.find('.//sensor/contact/collision').text, 'col')
        self.assertEqual(float(r.find('.//inertial/mass').text), .05)
        self.assertAlmostEqual(float(r.find('.//inertia/ixx').text), .05*(.04**2+.035**2)/12)
        self.assertAlmostEqual(float(r.find('.//inertia/iyy').text), .05*(.06**2+.035**2)/12)
        self.assertAlmostEqual(float(r.find('.//inertia/izz').text), .05*(.06**2+.04**2)/12)
        self.assertIsNotNone(r.find('.//plugin[@name="gz::sim::systems::PosePublisher"]'))

    def test_cylinder_uses_round_visual_and_collision_with_the_same_sensor(self):
        template = Path(get_package_share_directory('franka_gazebo_bringup')) / 'models/target_box/model.sdf'
        model = prism_model(template, 'cylinder_a', 'cylinder40')
        self.assertFalse(model.findall('.//geometry/box'))
        for element in ('visual', 'collision'):
            cylinder = model.find(f'.//{element}/geometry/cylinder')
            self.assertAlmostEqual(float(cylinder.findtext('radius')), .02)
            self.assertAlmostEqual(float(cylinder.findtext('length')), .06)
        self.assertEqual(model.findtext('.//sensor/contact/collision'), 'col')

    def test_all_source_centers_use_prism_height(self):
        legacy = legacy_module()
        cfg = legacy.workcell_layout.shelf_config(
            legacy.compartment.load_config(get_package_share_directory('fr3_cooperative_control')),
            legacy.workcell_layout.U_CELL)
        self.assertAlmostEqual(source_front(cfg), -.85)
        for row in range(1, 5):
            for col in (1, 2):
                center, support = source_center(cfg, row, col, .035)
                self.assertAlmostEqual(center[2]-support, .0175)
                self.assertAlmostEqual(center[1], -.88)
                self.assertEqual(center[0] < 0, col == 1)
        with self.assertRaises(ValueError):
            source_center(cfg, 4, 3, .035)


if __name__ == '__main__':
    unittest.main()
