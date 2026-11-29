"""Hand-off pedestal on the table (not a launch file).

A narrow block under the hand-off cell, so the box can be placed and picked with a side grasp:
the hand body hangs below the box beside the pedestal instead of hitting the tabletop. It is
part of table_link (one more box collision), so planning, the Gazebo model and the table contact
sensor all see it. Narrower than the box so the fingers never touch it.
"""
import xml.etree.ElementTree as ET

NAME = 'handoff_pedestal'
# The collision name contains "table_top_collision": the existing support / robot-touch checks
# (substring match) treat the pedestal as part of the hand-off surface.
COLLISION = 'table_top_collision_pedestal'


def table_top(root):
    """World z of the widest box collision of table_link (the tabletop)."""
    link = root.find("./link[@name='table_link']")
    best = None
    for c in link.findall('collision'):
        box = c.find('geometry/box')
        if box is None:
            continue
        sx, sy, sz = map(float, box.get('size').split())
        z = float(c.find('origin').get('xyz').split()[2]) if c.find('origin') is not None else 0.0
        if best is None or sx * sy > best[0]:
            best = (sx * sy, z + sz / 2)
    joint = root.find("./joint[@name='table_joint']/origin")
    return best[1] + (float(joint.get('xyz').split()[2]) if joint is not None else 0.0)


def add_pedestal(description, x, y, height, size):
    """Robot description with a size x size x height pedestal on the tabletop at (x, y)."""
    if height <= 0:
        return description
    root = ET.fromstring(description)
    top = table_top(root)
    link = root.find("./link[@name='table_link']")
    joint = root.find("./joint[@name='table_joint']/origin")
    ox, oy, oz = map(float, joint.get('xyz').split()) if joint is not None else (0, 0, 0)
    for kind in ('collision', 'visual'):
        element = ET.SubElement(link, kind, name=COLLISION if kind == 'collision' else f'{NAME}_{kind}')
        ET.SubElement(element, 'origin', xyz=f'{x - ox} {y - oy} {top + height / 2 - oz}',
                      rpy='0 0 0')
        ET.SubElement(ET.SubElement(element, 'geometry'), 'box', size=f'{size} {size} {height}')
        if kind == 'visual':
            material = ET.SubElement(element, 'material', name='pedestal_grey')
            ET.SubElement(material, 'color', rgba='0.45 0.45 0.48 1')
    return ET.tostring(root, encoding='unicode')
