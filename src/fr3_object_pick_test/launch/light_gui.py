"""Generate a per-run Gazebo view without changing the user's GUI configuration."""
import xml.etree.ElementTree as ET


def prepare_view(world, config):
    # Gazebo GUI files contain multiple top-level XML elements.
    body = config.read_text(encoding='utf-8').split('?>', 1)[-1]
    gui = ET.fromstring('<root>' + body + '</root>')
    keep = {'MinimalScene', 'GzSceneManager', 'InteractiveViewControl', 'WorldControl', 'WorldStats'}
    for element in list(gui):
        if element.tag != 'window' and element.get('filename') not in keep:
            gui.remove(element)
    if {plugin.get('filename') for plugin in gui.findall('plugin')} != keep:
        raise ValueError('Gazebo GUI configuration lacks required view plugins')
    gui.find('window/width').text = '800'
    gui.find('window/height').text = '600'
    gui.find("plugin[@filename='MinimalScene']/camera_pose").text = '-3 0 2.2 0 0.48 0'
    view = world.with_name('light.config')
    view.write_text('\n'.join(ET.tostring(child, encoding='unicode') for child in gui), encoding='utf-8')
    scene = ET.parse(world)
    for shadow in scene.findall('./world/light/cast_shadows'):
        shadow.text = 'false'
    scene.write(world, encoding='utf-8', xml_declaration=True)
    return view
