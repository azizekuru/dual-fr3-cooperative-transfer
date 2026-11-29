"""Eight-cell compartment shelves (4 rows x 2 columns): geometry and scene generation.

Not a launch file. Geometry, addressing and the Gazebo/MoveIt scene construction follow the
compartment prototype of the compartment-transfer-baseline branch (config/compartment_shelves.json
is the single source of the dimensions). Rows are numbered top to bottom (row 1 = top), columns
world -X (col 1) to +X (col 2). All positions are in the MoveIt world frame.
"""
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


def load_config(share):
    return json.loads((Path(share) / 'config' / 'compartment_shelves.json').read_text())


def shelf_parts(cfg):
    """(size, centre) of every box of one shelf, in the shelf frame: floors and roof first."""
    width, depth = cfg['width'], cfg['depth']
    side, divider, board = (cfg['side_thickness'], cfg['divider_thickness'],
                            cfg['board_thickness'])
    bottom, roof = cfg['floor_bottoms'][0], cfg['roof_bottom']
    height = roof + board - bottom
    parts = [((width, depth, board), (0, 0, z + board / 2))
             for z in cfg['floor_bottoms'] + [roof]]
    if cfg.get('side_style', 'panels') == 'open_posts':
        parts.extend(((side, side, roof + board), (x, y, (roof + board) / 2))
                     for x in (-(width - side) / 2, (width - side) / 2)
                     for y in (-(depth - side) / 2, (depth - side) / 2))
    elif cfg.get('side_style', 'panels') == 'panels':
        parts.extend([
            ((side, depth, roof + board), (-(width - side) / 2, 0, (roof + board) / 2)),
            ((side, depth, roof + board), ((width - side) / 2, 0, (roof + board) / 2))])
    else:
        raise ValueError('side_style must be open_posts or panels')
    if cfg.get('divider_style', 'panel') == 'open_posts':
        parts.extend(((divider, divider, height), (0, y, bottom + height / 2))
                     for y in (-(depth - divider) / 2, (depth - divider) / 2))
    elif cfg.get('divider_style', 'panel') == 'panel':
        parts.append(((divider, depth, height), (0, 0, bottom + height / 2)))
    else:
        raise ValueError('divider_style must be open_posts or panel')
    return parts


def cell_targets(cfg):
    """Every cell of both shelves: shelf id, row, col and the resting cube centre."""
    cell_width = (cfg['width'] - 2 * cfg['side_thickness'] - cfg['divider_thickness']) / 2
    xs = [-(cfg['divider_thickness'] + cell_width) / 2,
          (cfg['divider_thickness'] + cell_width) / 2]
    cells = []
    for shelf in cfg['shelves']:
        y = shelf['y'] + shelf['approach_sign'] * (cfg['depth'] / 2 - cfg['object_front_inset'])
        for row, floor in enumerate(reversed(cfg['floor_bottoms']), 1):
            z = floor + cfg['board_thickness'] + cfg['cube_side'] / 2
            for col, x in enumerate(xs, 1):
                cells.append({'shelf': shelf['id'], 'row': row, 'col': col, 'xyz': [x, y, z]})
    return cells


def cell(cfg, shelf, row, col):
    return next(c for c in cell_targets(cfg)
                if (c['shelf'], c['row'], c['col']) == (shelf, row, col))


def level_of(cfg, row):
    """Our bottom-up level number (1 = lowest board) of a top-down row."""
    return len(cfg['floor_bottoms']) + 1 - row


def board_collision(shelf, level):
    """Collision name of a floor board (parts are listed floors-first, bottom-up)."""
    return f'shelf_{shelf}_prototype_{level - 1}_collision'


def prototype_description(description, cfg):
    """Replace the shelf geometry of a robot description with the compartment shelves."""
    root = ET.fromstring(description)
    for shelf in cfg['shelves']:
        name = f"shelf_{shelf['id']}"
        link = root.find(f"./link[@name='{name}_link']")
        joint = root.find(f"./joint[@name='{name}_joint']/origin")
        if link is None or joint is None:
            raise ValueError(f'Missing shelf {name}')
        joint.set('xyz', f"0 {shelf['y']} 0")
        for element in list(link):
            if element.tag in ('visual', 'collision'):
                link.remove(element)
        for i, (size, xyz) in enumerate(shelf_parts(cfg)):
            for kind in ('visual', 'collision'):
                element = ET.SubElement(link, kind, name=f'{name}_prototype_{i}_{kind}')
                ET.SubElement(element, 'origin', xyz=' '.join(map(str, xyz)), rpy='0 0 0')
                ET.SubElement(ET.SubElement(element, 'geometry'), 'box',
                              size=' '.join(map(str, size)))
                if kind == 'visual':
                    material = ET.SubElement(element, 'material', name='prototype_wood')
                    ET.SubElement(material, 'color', rgba='0.75 0.58 0.36 1')
    return ET.tostring(root, encoding='unicode')


def add_planning_neighbours(description, cfg, neighbours):
    """Fixed collision links for the neighbour cubes (planning model only)."""
    root = ET.fromstring(description)
    side = cfg['cube_side']
    for c in neighbours:
        name = neighbour_name(c)
        link = ET.SubElement(root, 'link', name=name)
        geometry = ET.SubElement(ET.SubElement(link, 'collision'), 'geometry')
        ET.SubElement(geometry, 'box', size=f'{side} {side} {side}')
        joint = ET.SubElement(root, 'joint', name=name + '_joint', type='fixed')
        ET.SubElement(joint, 'parent', link='world')
        ET.SubElement(joint, 'child', link=name)
        ET.SubElement(joint, 'origin', xyz=' '.join(map(str, c['xyz'])), rpy='0 0 0')
    return ET.tostring(root, encoding='unicode')


def prune_shelf_collision_exceptions(srdf):
    """Drop SRDF collision exceptions of the old shelves/table: the new racks are checked."""
    root = ET.fromstring(srdf)
    for pair in list(root.findall('disable_collisions')):
        if any(pair.get(key) in ('shelf_1_link', 'shelf_2_link', 'table_link')
               for key in ('link1', 'link2')):
            root.remove(pair)
    return ET.tostring(root, encoding='unicode')


STATIC_LINKS = ('shelf_1_link', 'shelf_2_link', 'table_link')


def neighbour_name(c):
    return f"neighbour_s{c['shelf']}_r{c['row']}_c{c['col']}"


def allow_static_neighbour_pairs(srdf, neighbours):
    """Neighbour cubes rest on the boards: never report cube-vs-rack (or cube-vs-cube) contact.

    The cubes are fixed robot links, so a full-state collision check (one that includes the
    attached box) would otherwise always collide. Arms and held box stay checked against them.
    """
    root = ET.fromstring(srdf)
    names = [neighbour_name(c) for c in neighbours]
    for i, name in enumerate(names):
        for other in list(STATIC_LINKS) + names[i + 1:]:
            ET.SubElement(root, 'disable_collisions', link1=name, link2=other, reason='Never')
    return ET.tostring(root, encoding='unicode')


def physical_description(description, cfg, directory, contact_topic):
    """Gazebo robot description with compartment shelves and a target-shelf contact sensor.

    URDF fixed-joint lumping renames collisions, so the sensor lists the names produced by
    `gz sdf -p`. Returns the written URDF path.
    """
    physical = ET.fromstring(prototype_description(description, cfg))
    for gazebo in physical.findall('gazebo'):
        if gazebo.get('reference') in ('shelf_1_link', 'shelf_2_link'):
            for sensor in list(gazebo.findall('sensor')):
                gazebo.remove(sensor)
    gazebo = ET.SubElement(physical, 'gazebo', reference='shelf_2_link')
    sensor = ET.SubElement(gazebo, 'sensor', name='compartment_shelf_contacts', type='contact')
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '50'
    ET.SubElement(sensor, 'topic').text = contact_topic
    contact = ET.SubElement(sensor, 'contact')
    ET.SubElement(contact, 'topic').text = contact_topic
    path = Path(directory) / 'robot.urdf'
    path.write_text(ET.tostring(physical, encoding='unicode'))
    converted = ET.fromstring(subprocess.run(
        ['gz', 'sdf', '-p', str(path)], check=True, capture_output=True, text=True).stdout)
    rack = converted.find("./model/link[@name='shelf_2_link']")
    names = [c.get('name') for c in rack.findall('collision')
             if 'shelf_2_prototype_' in c.get('name', '')] if rack is not None else []
    if len(names) != len(shelf_parts(cfg)):
        raise ValueError('Converted shelf sensor geometry does not match the rack')
    for name in names:
        ET.SubElement(contact, 'collision').text = name
    # Table sensor: every tabletop collision after lumping (the tabletop and a pedestal).
    table = converted.find("./model/link[@name='table_link']")
    table_names = [c.get('name') for c in table.findall('collision')
                   if 'table_top_collision' in c.get('name', '')] if table is not None else []
    for gazebo in physical.findall('gazebo'):
        if gazebo.get('reference') != 'table_link':
            continue
        for sensor_contact in gazebo.findall('sensor/contact'):
            for old in list(sensor_contact.findall('collision')):
                sensor_contact.remove(old)
            for name in table_names:
                ET.SubElement(sensor_contact, 'collision').text = name
    path.write_text(ET.tostring(physical, encoding='unicode'))
    return path


def add_world_cube(world, cfg, c, z_offset):
    """Physical neighbour cube in a Gazebo world element (Gazebo z = MoveIt z + z_offset)."""
    name = f"shelf_{c['shelf']}_r{c['row']}_c{c['col']}_cube"
    model = ET.SubElement(world, 'model', name=name)
    x, y, z = c['xyz']
    ET.SubElement(model, 'pose').text = f'{x} {y} {z + z_offset} 0 0 0'
    link = ET.SubElement(model, 'link', name='link')
    side, mass = cfg['cube_side'], 0.05
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'mass').text = str(mass)
    inertia = ET.SubElement(inertial, 'inertia')
    for key in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'):
        ET.SubElement(inertia, key).text = str(
            mass * side * side / 6 if key in ('ixx', 'iyy', 'izz') else 0)
    colors = ['0.18 0.48 0.85 1', '0.90 0.45 0.12 1', '0.22 0.65 0.35 1', '0.66 0.30 0.72 1']
    for kind in ('collision', 'visual'):
        element = ET.SubElement(link, kind, name=kind)
        ET.SubElement(ET.SubElement(ET.SubElement(element, 'geometry'), 'box'),
                      'size').text = f'{side} {side} {side}'
        if kind == 'visual':
            material = ET.SubElement(element, 'material')
            for field in ('ambient', 'diffuse'):
                ET.SubElement(material, field).text = colors[c['row'] - 1]
        else:
            ode = ET.SubElement(ET.SubElement(ET.SubElement(element, 'surface'), 'friction'),
                                'ode')
            ET.SubElement(ode, 'mu').text = '1.0'
            ET.SubElement(ode, 'mu2').text = '1.0'
