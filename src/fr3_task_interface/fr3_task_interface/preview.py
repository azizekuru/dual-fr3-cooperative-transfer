"""Static Gazebo preview of a saved shelf plan; never launches robot controllers."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import uuid
import xml.etree.ElementTree as ET

from .inventory import Inventory, InventoryError
from .objects import geometry
from .physics import properties


def load_layout():
    from ament_index_python.packages import get_package_share_directory
    share = Path(get_package_share_directory('fr3_cooperative_control'))
    def module(name):
        spec = importlib.util.spec_from_file_location('preview_' + name, share / 'launch' / (name + '.py'))
        result = importlib.util.module_from_spec(spec);spec.loader.exec_module(result)
        return result
    compartment, workcell = module('compartment_layout'), module('workcell_layout')
    cfg = compartment.load_config(share)
    cfg = workcell.shelf_config(cfg, workcell.U_CELL)
    return cfg, compartment.shelf_parts(cfg)


def add_model(world, name, xyz, primitive, color, physical=None):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'false' if physical else 'true'
    ET.SubElement(model, 'pose').text = ' '.join(str(v) for v in (*xyz, 0, 0, 0))
    link = ET.SubElement(model, 'link', name='body')
    if physical:
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = str(physical['mass_kg'])
        inertia = ET.SubElement(inertial, 'inertia')
        for axis, value in zip(('ixx', 'iyy', 'izz'), physical['inertia_kg_m2']):
            ET.SubElement(inertia, axis).text = str(value)
        for axis in ('ixy', 'ixz', 'iyz'):
            ET.SubElement(inertia, axis).text = '0'
        publisher = ET.SubElement(model, 'plugin', filename='gz-sim-pose-publisher-system',
                                  name='gz::sim::systems::PosePublisher')
        for key, value in {'publish_model_pose': 'true', 'publish_link_pose': 'false',
                           'publish_nested_model_pose': 'false', 'use_pose_vector_msg': 'false',
                           'update_frequency': '100'}.items():
            ET.SubElement(publisher, key).text = value
    for kind in ('visual', 'collision'):
        element = ET.SubElement(link, kind, name=kind)
        shape = ET.SubElement(element, 'geometry')
        if primitive['type'] == 'box':
            box = ET.SubElement(shape, 'box')
            ET.SubElement(box, 'size').text = ' '.join(map(str, primitive['size_m']))
        else:
            cylinder = ET.SubElement(shape, 'cylinder')
            ET.SubElement(cylinder, 'radius').text = str(primitive['radius_m'])
            ET.SubElement(cylinder, 'length').text = str(primitive['height_m'])
        if kind == 'visual':
            material = ET.SubElement(element, 'material')
            ET.SubElement(material, 'ambient').text = color
            ET.SubElement(material, 'diffuse').text = color
        elif physical:
            ode = ET.SubElement(ET.SubElement(ET.SubElement(element, 'surface'), 'friction'), 'ode')
            ET.SubElement(ode, 'mu').text = str(physical['friction'])
            ET.SubElement(ode, 'mu2').text = str(physical['friction'])


def build_world(inventory, cfg, parts, z_offset=0.05, *, dynamic=False, mass_kg=0.05, friction=1.0):
    inventory.validate()
    if (len(cfg['floor_bottoms']) != 4 or {s['id'] for s in cfg['shelves']} != {1, 2}):
        raise InventoryError('Önizleme 4 satırlı, 2 raflı düzeni bekliyor.')
    if inventory.data['needs_reconciliation'] or any(
            c['state'] == 'unknown' for c in inventory.data['cells'].values()):
        raise InventoryError('Belirsiz konumları önizlemeden önce raf planını doğrula.')
    sdf = ET.Element('sdf', version='1.9');world = ET.SubElement(sdf, 'world', name='fr3_object_preview')
    ET.SubElement(world, 'gravity').text = '0 0 -9.81'
    physics = ET.SubElement(world, 'physics', name='physics', type='ignored')
    ET.SubElement(physics, 'max_step_size').text = '0.001'
    ET.SubElement(physics, 'real_time_factor').text = '1.0'
    for library, system in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                            ('scene-broadcaster', 'SceneBroadcaster')]:
        ET.SubElement(world, 'plugin', filename=f'gz-sim-{library}-system',
                      name=f'gz::sim::systems::{system}')
    light = ET.SubElement(world, 'light', name='sun', type='directional')
    ET.SubElement(light, 'pose').text = '0 0 5 0 0 0'
    ET.SubElement(light, 'diffuse').text = '0.9 0.9 0.9 1'
    ET.SubElement(light, 'direction').text = '-0.4 0.2 -1'
    add_model(world, 'ground', (0, 0, -0.015), {'type': 'box', 'size_m': [5, 5, 0.03]}, '0.65 0.65 0.65 1')
    cell_width = (cfg['width'] - 2 * cfg['side_thickness'] - cfg['divider_thickness']) / 2
    xs = [-(cfg['divider_thickness'] + cell_width) / 2, (cfg['divider_thickness'] + cell_width) / 2]
    floors = list(reversed(cfg['floor_bottoms']))
    colors = {'cube': '0.15 0.45 0.95 1', 'cuboid': '0.95 0.50 0.10 1', 'cylinder': '0.15 0.75 0.35 1'}
    for shelf in cfg['shelves']:
        for i, (size, xyz) in enumerate(parts):
            x, y, z = xyz
            add_model(world, f"shelf_{shelf['id']}_part_{i}", (x, shelf['y'] + y, z + z_offset),
                      {'type': 'box', 'size_m': size}, '0.55 0.43 0.30 1')
    for key, cell in inventory.data['cells'].items():
        if cell['state'] != 'occupied':
            continue
        shelf_id, row, col = int(key[1]), int(key[3]), int(key[5])
        shelf = next(s for s in cfg['shelves'] if s['id'] == shelf_id)
        obj = inventory.data['objects'][cell['object_id']]
        xsize, ysize, height = obj['dimensions_m']
        floor = floors[row - 1];surface = floor + cfg['board_thickness']
        ceiling = cfg['roof_bottom'] if row == 1 else floors[row - 2]
        y = shelf['y'] + shelf['approach_sign'] * (cfg['depth'] / 2 - cfg['object_front_inset'])
        if (xsize >= cell_width or abs(y - shelf['y']) + ysize / 2 > cfg['depth'] / 2 + 1e-9 or
                surface + height >= ceiling):
            raise InventoryError(f'{key}: nesne boyutları bölmeye sığmıyor.')
        add_model(world, key + '_' + obj['shape'],
                  (xs[col - 1], y, surface + height / 2 + z_offset + (0.001 if dynamic else 0)),
                  geometry(obj), colors[obj['shape']],
                  properties(obj, mass_kg, friction) if dynamic else None)
    return sdf


def main(argv=None):
    parser = argparse.ArgumentParser(description='Kayıtlı raf planının sabit nesneli Gazebo önizlemesi.')
    parser.add_argument('--state', type=Path, required=True)
    parser.add_argument('--out', type=Path, help='yeni .sdf dosyası; varsayılan: geçici klasör')
    parser.add_argument('--generate-only', action='store_true')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--physics', action='store_true', help='dinamik nesneler; robotlar başlatılmaz')
    args = parser.parse_args(argv)
    try:
        state_path = args.state.expanduser().resolve()
        if not state_path.is_file():
            raise InventoryError('Raf kaydı bulunamadı; önce menüde raf planını oluştur.')
        # Read only: do not create/reset the inventory or change reservations.
        inventory = Inventory(json.loads(state_path.read_text(encoding='utf-8')))
        cfg, parts = load_layout()
        world = build_world(inventory, cfg, parts, dynamic=args.physics)
        destination = args.out or Path(tempfile.mkdtemp(prefix='fr3_object_preview_')) / 'preview.sdf'
        destination = destination.expanduser().resolve()
        if destination.suffix.lower() != '.sdf':
            raise InventoryError('Önizleme dosyası .sdf ile bitmeli.')
        destination.parent.mkdir(parents=True, exist_ok=True)
        with destination.open('x', encoding='utf-8') as stream:
            ET.indent(world);stream.write(ET.tostring(world, encoding='unicode'))
        print(f'Önizleme dosyası: {destination}', flush=True)
        print(f"Raf kaydı sürümü: {inventory.data['revision']}. Tanım değişince önizlemeyi yeniden aç.", flush=True)
        print('Küp: mavi | Prizma: turuncu | Silindir: yeşil', flush=True)
        print(('Dinamik model: her nesne 50 g, sürtünme 1.0; kavrama testi yapılmaz.' if args.physics
               else 'Sabit görsel önizleme; fizik/kavrama testi yapılmaz.') + ' Raf kaydı değişmez.', flush=True)
        if args.generate_only:
            return 0
        env = dict(os.environ, GZ_PARTITION='fr3_preview_' + uuid.uuid4().hex)
        process = subprocess.Popen(['gz', 'sim', '-r', *(['-s'] if args.headless else []), str(destination)],
                                   env=env, start_new_session=True)
        try:
            return process.wait()
        except KeyboardInterrupt:
            return 0
        finally:
            for sig, timeout in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
                try:os.killpg(process.pid, sig)
                except ProcessLookupError:break
                try:process.wait(timeout=timeout);break
                except subprocess.TimeoutExpired:continue
    except (InventoryError, OSError, ValueError) as error:
        print(f'Önizleme açılamadı: {error}')
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
