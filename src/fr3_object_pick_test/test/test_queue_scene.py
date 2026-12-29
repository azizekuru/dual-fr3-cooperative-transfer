import copy
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from fr3_task_interface.inventory import CELLS, Inventory, cell_key
from fr3_task_interface.objects import definition
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'launch'))
from prism_scene import legacy_module
from prism_queue_scene import queue_inventory, scene_objects, object_model, idle_objects


def demo(count):
    data = Inventory.initial_state()
    data['objects'] = {}
    for key in CELLS:
        data['cells'][key] = {'state':'empty','object_id':None}
    for i in range(count):
        key = CELLS[i];object_id = f'prism_{i+1:02d}'
        data['objects'][object_id] = definition('prism60')
        data['cells'][key] = {'state':'occupied','object_id':object_id}
    inv = Inventory(data)
    for a,b in zip(CELLS[:count],CELLS[8:8+count]):
        inv.prepare(a,b)
    return inv


class QueueSceneTests(unittest.TestCase):
    def test_idle_selection_protects_all_queued_objects(self):
        records = [{'object_id':str(i)} for i in range(8)]
        tasks = records[2:5]
        flags = dict(enabled=True, live=False, probe=False)
        self.assertEqual(idle_objects(records,tasks,**flags),set('01567'))
        for override in [dict(enabled=False),dict(live=True),dict(probe=True)]:
            self.assertFalse(idle_objects(records,tasks,**{**flags,**override}))
        self.assertFalse(idle_objects(records,records,**flags))
        with self.assertRaises(ValueError):
            idle_objects(records,[{'object_id':'missing'}],**flags)

    def test_idle_contacts_only_removes_unused_sensor(self):
        template = Path(get_package_share_directory('franka_gazebo_bringup'))/'models/target_box/model.sdf'
        for profile in ('cube40','prism60','cylinder40'):
            record = {'object_id':'test','spec':definition(profile)}
            active = object_model(template,record,omit_idle_contacts=True)
            self.assertEqual(ET.tostring(active),ET.tostring(object_model(template,record)))
            expected = object_model(template,record,idle=True)
            link = expected.find('./model/link')
            link.remove(link.find("sensor[@name='box_contacts']"))
            result = object_model(template,record,idle=True,omit_idle_contacts=True)
            self.assertIsNotNone(result.find('.//collision'))
            self.assertEqual(ET.tostring(result),ET.tostring(expected))

    def test_idle_sdf_only_changes_pose_frequency(self):
        template = Path(get_package_share_directory('franka_gazebo_bringup'))/'models/target_box/model.sdf'
        for profile in ('cube40','prism60','cylinder40'):
            record = {'object_id':'idle','spec':definition(profile)}
            normal = object_model(template,record)
            idle = object_model(template,record,idle=True)
            self.assertEqual(idle.find('.//update_frequency').text,'25')
            self.assertEqual(normal.find('.//update_frequency').text,'100')
            idle.find('.//update_frequency').text='100'
            self.assertEqual(ET.tostring(normal),ET.tostring(idle))

    def cfg(self):
        legacy = legacy_module()
        return legacy.workcell_layout.shelf_config(legacy.compartment.load_config(get_package_share_directory('fr3_cooperative_control')),dict(legacy.workcell_layout.U_CELL))

    def test_queue_is_not_limited_to_two_and_input_is_unchanged(self):
        for count in (1,2,8):
            data = demo(count).data;before = copy.deepcopy(data)
            inv,tasks = queue_inventory(data)
            records = scene_objects(inv.data,self.cfg())
            self.assertEqual(len(tasks),count);self.assertEqual(len(records),count)
            self.assertEqual(len({r['pose_topic'] for r in records}),count)
            self.assertEqual(data,before)

    def test_unsupported_task_and_empty_or_uncertain_input_are_rejected(self):
        inv = demo(1)
        data = copy.deepcopy(inv.data);data['objects']['prism_01']['dimensions_m'] = [.07, .04, .035]
        with self.assertRaises(ValueError): queue_inventory(data)
        with self.assertRaises(ValueError): queue_inventory(Inventory.initial_state())
        data = copy.deepcopy(inv.data);data['needs_reconciliation'] = True
        with self.assertRaises(ValueError): queue_inventory(data)

    def test_selecting_cylinder_keeps_other_prepared_tasks(self):
        inv = demo(3)
        data = copy.deepcopy(inv.data)
        data['objects']['prism_02'] = definition('cylinder40')
        data['objects']['prism_03'] = definition('cube40')
        selected = data['tasks'][1]['id']
        loaded, tasks = queue_inventory(data, selected)
        self.assertEqual([(task['id'], task['object_profile']) for task in tasks], [(selected, 'cylinder40')])
        self.assertEqual(loaded.data, data)
        self.assertEqual([task['object_profile'] for task in queue_inventory(data)[1]], ['prism60', 'cylinder40', 'cube40'])

    def test_idle_objects_are_kept_and_targets_use_actual_shape_height(self):
        data = demo(2).data
        # A completed transfer is not discarded when another task is pending.
        data['tasks'][0]['status'] = 'succeeded'
        data['cells'][CELLS[0]] = {'state':'empty','object_id':None}
        data['cells'][cell_key(2,3,1)] = {'state':'occupied','object_id':'prism_01'}
        records = scene_objects(data,self.cfg())
        self.assertEqual(len(records),2)
        placed = next(r for r in records if r['object_id']=='prism_01')
        self.assertEqual(placed['shelf_link'],'shelf_2_link')
        self.assertAlmostEqual(placed['center'][2]-.0175,placed['surface'])

    def test_models_preserve_sensor_and_correct_cylinder_inertia(self):
        template = Path(get_package_share_directory('franka_gazebo_bringup'))/'models/target_box/model.sdf'
        record = {'object_id':'idle_cylinder','spec':definition('cylinder40')}
        root = object_model(template,record)
        self.assertEqual(root.find('model').get('name'),'idle_cylinder')
        self.assertEqual(len(root.findall('.//geometry/cylinder')),2)
        self.assertEqual(root.find('.//sensor/contact/collision').text,'col')
        self.assertAlmostEqual(float(root.find('.//inertia/izz').text),.05*.02**2/2)

    def test_oversized_idle_object_rejected_before_spawn(self):
        data = demo(1).data
        data['objects']['idle_large'] = {'label':'Large cube','shape':'cube','dimensions_m':[1.,1.,1.]}
        data['cells'][CELLS[1]] = {'state':'occupied','object_id':'idle_large'}
        with self.assertRaises(ValueError):
            scene_objects(data,self.cfg())


if __name__=='__main__':
    unittest.main()
