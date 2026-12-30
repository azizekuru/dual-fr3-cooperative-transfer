"""Separate one-prism scene; no task menu inventory is read or modified."""
import importlib.util
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from fr3_task_interface.objects import definition, geometry
from fr3_task_interface.physics import properties
from prism_identity import object_binding


def legacy_module():
    share = Path(get_package_share_directory('fr3_cooperative_control'))
    spec = importlib.util.spec_from_file_location('prism_legacy_launch', share / 'launch/table_handoff_test.launch.py')
    module = importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def prism_model(template, object_id='target_box', object_profile='prism60'):
    object_binding(object_id)
    spec = definition(object_profile);physical = properties(spec)
    root = ET.parse(template).getroot()
    root.find('model').set('name', object_id)
    dimensions = geometry(spec)
    for parent in root.findall('.//geometry'):
        if dimensions['type'] == 'cylinder':
            parent.remove(parent.find('box'))
            cylinder = ET.SubElement(parent, 'cylinder')
            ET.SubElement(cylinder, 'radius').text = str(dimensions['radius_m'])
            ET.SubElement(cylinder, 'length').text = str(dimensions['height_m'])
        else:
            parent.find('box/size').text = ' '.join(map(str, dimensions['size_m']))
    root.find('.//inertial/mass').text = str(physical['mass_kg'])
    inertia = root.find('.//inertial/inertia')
    for axis, value in zip(('ixx', 'iyy', 'izz'), physical['inertia_kg_m2']):
        inertia.find(axis).text = str(value)
    for field in ('ambient', 'diffuse'):
        root.find(f'.//visual/material/{field}').text = (
            '0.18 0.66 0.38 1' if dimensions['type'] == 'cylinder' else '0.90 0.45 0.12 1')
    return root


def cell_center(cfg, shelf_id, row, col, height):
    if row not in range(1, 5) or col not in (1, 2):
        raise ValueError('Invalid source cell')
    shelf = next(s for s in cfg['shelves'] if s['id'] == shelf_id)
    width = (cfg['width'] - 2*cfg['side_thickness'] - cfg['divider_thickness'])/2
    x = (-1 if col == 1 else 1)*(cfg['divider_thickness'] + width)/2
    y = shelf['y'] + shelf['approach_sign']*(cfg['depth']/2-cfg['object_front_inset'])
    surface = list(reversed(cfg['floor_bottoms']))[row-1] + cfg['board_thickness']
    return [x, y, surface+height/2], surface


def source_center(cfg, row, col, height):
    return cell_center(cfg, 1, row, col, height)


def shelf_hold_parameters(cfg, row, col, height=.035):
    center, surface = cell_center(cfg, 2, row, col, height)
    shelf = next(s for s in cfg['shelves'] if s['id'] == 2)
    front = shelf['y'] + shelf['approach_sign']*cfg['depth']/2
    return {'right_shelf_target': [center[0], front+shelf['approach_sign']*.30, center[2]+.04],
            'right_shelf_front_y': front, 'right_shelf_surface': surface,
            'right_support_collision': legacy_module().compartment.board_collision(2, 5-row),
            'target_row': row, 'target_col': col}


def source_front(cfg):
    shelf = next(s for s in cfg['shelves'] if s['id'] == 1)
    return shelf['y'] + shelf['approach_sign'] * cfg['depth']/2


def carry_parameters(legacy, description, layout, height=0.035):
    root = ET.fromstring(description)
    table_boxes = legacy._link_boxes(root, 'table_link')
    table_center, table_size = max(table_boxes, key=lambda b: b[1][0]*b[1][1])
    highest_support = max(c[2]+s[2]/2 for c, s in table_boxes)
    place_center, place_size = max(table_boxes, key=lambda b: b[0][2]+b[1][2]/2)
    environment = [v for link in ('table_link', 'shelf_1_link', 'shelf_2_link')
                   for c, s in legacy._link_boxes(root, link) for v in c+s]
    return {'carry_table_center': table_center, 'carry_table_size': table_size,
            'carry_environment_boxes': environment,
            'place_surface': highest_support,
            'place_center': [place_center[0], place_center[1], highest_support+height/2],
            'place_support_size': place_size,
            # A holding point 50 mm inside the near table edge avoids the wrist
            # limit/singularity at the centre with the unchanged level side grasp.
            'carry_target': [layout['handoff_x'], table_center[1]-table_size[1]/2+0.05,
                             highest_support+0.12+height/2]}


def shadowless_world(source):
    """World SDF with shadows disabled: lights cast none and the scene renders none.

    Shadows only change the picture, never physics or contacts, and rendering
    them costs the Gazebo GUI noticeable GPU/CPU time on slow machines.
    """
    root = ET.parse(source).getroot()
    world = root.find('world')
    for light in world.iter('light'):
        cast = light.find('cast_shadows')
        if cast is None:
            cast = ET.SubElement(light, 'cast_shadows')
        cast.text = 'false'
    scene = world.find('scene')
    if scene is None:
        scene = ET.Element('scene')
        world.insert(0, scene)
    shadows = scene.find('shadows')
    if shadows is None:
        shadows = ET.SubElement(scene, 'shadows')
    shadows.text = 'false'
    return ET.tostring(root, encoding='utf-8', xml_declaration=True)


def generate(row, col, target_row=3, target_col=1, object_id='target_box', object_profile='prism60'):
    binding = object_binding(object_id)
    legacy = legacy_module()
    control = get_package_share_directory('fr3_cooperative_control')
    bringup = Path(get_package_share_directory('franka_gazebo_bringup'))
    moveit, _, parameters = legacy.moveit_setup('1.25')
    layout = dict(legacy.workcell_layout.U_CELL)
    cfg = legacy.workcell_layout.shelf_config(legacy.compartment.load_config(control), layout)
    def arrange(xml):
        xml = legacy.workcell_layout.apply_robot_and_table(xml, layout)
        return legacy.pedestal.add_pedestal(xml, 0, 0, 0.08, 0.06)
    description = legacy.compartment.prototype_description(arrange(moveit.robot_description['robot_description']), cfg)
    moveit.robot_description['robot_description'] = description
    moveit.robot_description_semantic['robot_description_semantic'] = legacy.compartment.prune_shelf_collision_exceptions(
        legacy.workcell_layout.srdf(moveit.robot_description_semantic['robot_description_semantic'], layout))
    folder = Path(tempfile.mkdtemp(prefix='fr3_prism_pick_'))
    gazebo = arrange(legacy.gazebo_robot_xml(str(bringup), '1.25', False, 100.0))
    robot_file = legacy.compartment.physical_description(gazebo, cfg, folder, '/compartment/shelf2_contacts')
    spec = definition(object_profile)
    model = prism_model(bringup / 'models/target_box/model.sdf', object_id, object_profile)
    model_file = folder / 'prism.sdf';ET.ElementTree(model).write(model_file)
    world_file = folder / 'world.sdf'
    world_file.write_bytes(shadowless_world(bringup / 'worlds/placement.sdf'))
    center, surface = source_center(cfg, row, col, spec['dimensions_m'][2])
    parameters.append({'object_dimensions': spec['dimensions_m'], 'object_shape': spec['shape']})
    parameters.append({'source_front_y': source_front(cfg)})
    parameters.append(carry_parameters(legacy, description, layout, spec['dimensions_m'][2]))
    parameters.append(shelf_hold_parameters(cfg, target_row, target_col, spec['dimensions_m'][2]))
    parameters.append({key: binding[key] for key in ('object_id', 'object_pose_topic', 'object_contact_topic')})
    return moveit, parameters, folder, str(robot_file), world_file, model_file, center, surface
