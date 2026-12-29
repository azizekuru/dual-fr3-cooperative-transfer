import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'launch'))
from light_gui import prepare_view


class LightViewTest(unittest.TestCase):
    def test_visual_changes_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp) / 'gui.config'
            world = Path(tmp) / 'world.sdf'
            original = ('<window><width>1000</width><height>845</height></window>'
                        '<plugin filename="MinimalScene"><camera_pose/></plugin>' +
                        ''.join(f'<plugin filename="{name}"/>' for name in (
                            'WorldControl', 'GzSceneManager', 'InteractiveViewControl',
                            'WorldStats', 'ComponentInspector')))
            config.write_text(original)
            scene = ('<sdf><world><physics><max_step_size>0.001</max_step_size></physics>'
                     '<light><cast_shadows>true</cast_shadows></light>'
                     '<plugin name="Contact" /></world></sdf>')
            world.write_text(scene)
            view = prepare_view(world, config).read_text()
            self.assertEqual(config.read_text(), original)
            self.assertNotIn('ComponentInspector', view)
            self.assertIn('WorldControl', view)
            self.assertEqual(ET.tostring(ET.parse(world).getroot(), encoding='unicode'),
                             scene.replace('true', 'false'))

    def test_missing_controls(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp) / 'gui.config'
            config.write_text('<window/>')
            with self.assertRaises(ValueError):
                prepare_view(Path(tmp) / 'world.sdf', config)
