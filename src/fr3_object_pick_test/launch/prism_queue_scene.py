"""Inventory-derived models for a sequential, single-session experiment."""
import copy
import xml.etree.ElementTree as ET
from fr3_task_interface.inventory import Inventory
from fr3_task_interface.objects import validate_object, geometry, transfer_profile
from fr3_task_interface.physics import properties
from prism_identity import object_binding
from prism_scene import cell_center


def queue_inventory(data, task_id=''):
    inventory = Inventory(data)
    if inventory.data['needs_reconciliation'] or any(t['status'] == 'running' for t in inventory.data['tasks']):
        raise ValueError('Queue needs physical reconciliation before a new simulation.')
    tasks = [copy.deepcopy(t) for t in inventory.data['tasks']
             if t['status'] == 'prepared' and (not task_id or t['id'] == task_id)]
    if not tasks:
        raise ValueError('Selected task is not prepared.' if task_id else 'No prepared tasks.')
    for task in tasks:
        task['object_profile'] = transfer_profile(inventory.data['objects'][task['object_id']])
    for object_id in inventory.data['objects']:
        object_binding(object_id)
    return inventory, tasks


def scene_objects(data, cfg):
    result = []
    for cell, slot in data['cells'].items():
        if slot['state'] == 'unknown':
            raise ValueError('Unknown cell cannot be spawned.')
        if slot['state'] == 'empty':
            continue
        object_id = slot['object_id'];spec = data['objects'][object_id]
        validate_object(spec);binding = object_binding(object_id)
        width = (cfg['width']-2*cfg['side_thickness']-cfg['divider_thickness'])/2
        floors = sorted(cfg['floor_bottoms'])
        height = min(b-a for a,b in zip(floors,floors[1:]))-cfg['board_thickness']
        x,y,z = spec['dimensions_m']
        if x>width-.03 or y/2>cfg['object_front_inset']-.005 or z>height-.015:
            raise ValueError(f'Object does not fit the resting-cell clearance: {object_id}')
        shelf, row, col = int(cell[1]), int(cell[3]), int(cell[5])
        center, surface = cell_center(cfg, shelf, row, col, spec['dimensions_m'][2])
        result.append({'object_id': object_id, 'cell': cell, 'spec': copy.deepcopy(spec),
                       'center': center, 'surface': surface, 'shelf_link': f'shelf_{shelf}_link',
                       'pose_topic': binding['object_pose_topic'], 'contact_topic': binding['object_contact_topic']})
    return result


def idle_objects(records, tasks, *, enabled, live, probe):
    """Only a fixed queue can rule out later contact subscribers."""
    if not enabled or live or probe or not tasks:
        return set()
    ids = {record['object_id'] for record in records}
    active = {task['object_id'] for task in tasks}
    if not active <= ids:
        raise ValueError('A queued object is absent from the scene')
    return ids - active


def object_model(template, record, *, idle=False, omit_idle_contacts=False):
    root = ET.parse(template).getroot();root.find('model').set('name', record['object_id'])
    if idle:
        rate = root.find(".//plugin[@name='gz::sim::systems::PosePublisher']/update_frequency")
        if rate is None:
            raise ValueError('Missing pose publisher for idle object')
        rate.text = '25'
        if omit_idle_contacts:
            # Only the observation sensor is unused. Keep the collision and contact surface.
            sensors = [(link, sensor) for link in root.findall('./model/link')
                       for sensor in link.findall("sensor[@name='box_contacts']")
                       if sensor.get('type') == 'contact']
            if len(sensors) != 1:
                raise ValueError('Expected one box_contacts sensor on idle object')
            link, sensor = sensors[0]
            link.remove(sensor)
    spec = record['spec'];g = geometry(spec);physical = properties(spec)
    for parent in root.findall('.//geometry'):
        for child in list(parent):
            parent.remove(child)
        if g['type'] == 'box':
            ET.SubElement(ET.SubElement(parent, 'box'), 'size').text = ' '.join(map(str, g['size_m']))
        else:
            cylinder = ET.SubElement(parent, 'cylinder')
            ET.SubElement(cylinder, 'radius').text = str(g['radius_m'])
            ET.SubElement(cylinder, 'length').text = str(g['height_m'])
    root.find('.//inertial/mass').text = str(physical['mass_kg'])
    for name, value in zip(('ixx', 'iyy', 'izz'), physical['inertia_kg_m2']):
        root.find(f'.//inertia/{name}').text = str(value)
    return root
