"""Work-cell layout variants (not a launch file).

"current": the original cell (arms on the floor at y=-+0.6 facing +-x, shelves at y=-1.2/+1.25,
table 0.8 x 0.6 x 0.40 m).
"u_cell": shelves face each other along y with the table between them; both arms stand side by
side on stands at x=robot_x, facing -x, so that for each arm its shelf and the hand-off are about
90 degrees apart (instead of 180) and every shelf cell is in reach.

All functions patch XML strings / the compartment config; positions are in the MoveIt world frame.
"""
import copy
import math
import xml.etree.ElementTree as ET

U_CELL = {
    'robot_x': 0.40, 'robot_y': 0.45, 'robot_z': 0.30, 'robot_yaw': math.pi,
    'stand_size': 0.25, 'shelf_front': 0.85,
    'table_x': 0.50, 'table_y': 0.40, 'table_top': 0.60, 'table_center_x': 0.0,
    'handoff_x': 0.0, 'handoff_y': 0.0,
}


def shelf_config(cfg, layout):
    """Compartment config with the shelves moved so their front faces are at -+shelf_front."""
    out = copy.deepcopy(cfg)
    for shelf in out['shelves']:
        sign = -1.0 if shelf['id'] == 1 else 1.0
        shelf['y'] = sign * (layout['shelf_front'] + cfg['depth'] / 2)
    return out


def apply_robot_and_table(description, layout):
    """Move the arm mounts, add their stands and resize/raise the table."""
    root = ET.fromstring(description)
    for side, sign in (('left', -1.0), ('right', 1.0)):
        origin = root.find(f"./joint[@name='fr3_duo_mount_{side}_joint']/origin")
        if origin is None:
            raise ValueError(f'Missing fr3_duo_mount_{side}_joint')
        origin.set('xyz', f"{layout['robot_x']} {sign * layout['robot_y']} {layout['robot_z']}")
        origin.set('rpy', f"0 0 {layout['robot_yaw']}")
        if layout['robot_z'] > 0:
            name = f'robot_stand_{side}'
            link = ET.SubElement(root, 'link', name=name)
            size = layout['stand_size']
            # Mass is required: the URDF -> SDF conversion drops massless links (the stands were
            # invisible in Gazebo and the arms looked like floating).
            inertial = ET.SubElement(link, 'inertial')
            ET.SubElement(inertial, 'origin', xyz='0 0 0', rpy='0 0 0')
            ET.SubElement(inertial, 'mass', value='30.0')
            ET.SubElement(inertial, 'inertia', ixx='0.5', ixy='0', ixz='0', iyy='0.5', iyz='0',
                          izz='0.5')
            for kind in ('collision', 'visual'):
                element = ET.SubElement(link, kind, name=f'{name}_{kind}')
                ET.SubElement(element, 'origin', xyz='0 0 0', rpy='0 0 0')
                ET.SubElement(ET.SubElement(element, 'geometry'), 'box',
                              size=f"{size} {size} {layout['robot_z'] - 0.002}")
                if kind == 'visual':
                    material = ET.SubElement(element, 'material', name='stand_grey')
                    ET.SubElement(material, 'color', rgba='0.3 0.3 0.33 1')
            joint = ET.SubElement(root, 'joint', name=name + '_joint', type='fixed')
            ET.SubElement(joint, 'parent', link='world')
            ET.SubElement(joint, 'child', link=name)
            ET.SubElement(joint, 'origin', rpy='0 0 0', xyz=(
                f"{layout['robot_x']} {sign * layout['robot_y']} {(layout['robot_z'] - 0.002) / 2}"))
    table = root.find("./link[@name='table_link']")
    legs = [e for e in table.findall('visual') if e.find('geometry/cylinder') is not None]
    for i, leg in enumerate(legs):  # table legs: to the new corners, new height
        cylinder = leg.find('geometry/cylinder')
        length = layout['table_top'] - 0.04
        cylinder.set('length', f'{length}')
        sx = 1 if i % 2 == 0 else -1
        sy = 1 if i < 2 else -1
        leg.find('origin').set('xyz', (
            f"{layout['table_center_x'] + sx * (layout['table_x'] / 2 - 0.05)} "
            f"{sy * (layout['table_y'] / 2 - 0.05)} {length / 2}"))
    for element in list(table):
        if element.tag in ('collision', 'visual') and element.find('geometry/box') is not None:
            box = element.find('geometry/box')
            sx, sy, sz = map(float, box.get('size').split())
            if sx * sy < 0.2:  # keep small parts (a pedestal), resize the tabletop
                continue
            box.set('size', f"{layout['table_x']} {layout['table_y']} {sz}")
            origin = element.find('origin')
            if origin is None:
                origin = ET.SubElement(element, 'origin', rpy='0 0 0')
            origin.set('xyz', f"{layout['table_center_x']} 0 {layout['table_top'] - sz / 2}")
    return ET.tostring(root, encoding='unicode')


def srdf(semantic, layout):
    """Stands touch their arm bases; arms side by side may now touch each other: re-enable the
    former left-vs-right "Never" exceptions (they were 1.2 m apart facing away)."""
    root = ET.fromstring(semantic)
    for pair in list(root.findall('disable_collisions')):
        a, b = pair.get('link1'), pair.get('link2')
        if (a.startswith('left_') and b.startswith('right_')) or \
           (a.startswith('right_') and b.startswith('left_')):
            root.remove(pair)
    if layout['robot_z'] > 0:
        for side in ('left', 'right'):
            for link in ('link0', 'link1'):
                ET.SubElement(root, 'disable_collisions', link1=f'robot_stand_{side}',
                              link2=f'{side}_fr3v2_{link}', reason='Adjacent')
    return ET.tostring(root, encoding='unicode')
