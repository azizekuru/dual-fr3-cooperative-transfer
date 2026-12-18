"""Bounded, isolated Gazebo settling check. No robot or ROS bridge is started."""
import argparse
from collections import deque
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET

from .inventory import Inventory, InventoryError
from .physics import pose_metrics
from .preview import build_world, load_layout


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state', type=Path, required=True)
    parser.add_argument('--out', type=Path, help='yeni sonuç klasörü')
    parser.add_argument('--seconds', type=float, default=5.0, help='simülasyon süresi; en az 4 s')
    args = parser.parse_args(argv)
    if not 4 <= args.seconds <= 30:
        parser.error('--seconds 4–30 aralığında olmalı')
    try:
        raw = args.state.expanduser().read_bytes()
        inventory = Inventory(json.loads(raw))
        cfg, parts = load_layout()
        world = build_world(inventory, cfg, parts, dynamic=True)
        directory = args.out.expanduser().resolve() if args.out else Path(tempfile.mkdtemp(prefix='fr3_physics_'))
        if args.out:
            directory.mkdir(parents=True, exist_ok=False)
        path = directory / 'world.sdf';ET.indent(world)
        path.write_text(ET.tostring(world, encoding='unicode'), encoding='utf-8')
        # Set the partition before importing/constructing Gazebo transport in this process.
        os.environ['GZ_PARTITION'] = 'fr3_physics_' + uuid.uuid4().hex
        from gz.transport13 import Node
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.world_stats_pb2 import WorldStatistics
        node = Node();lock = threading.Lock();clock = [None]
        expected, history = {}, {}
        for model in world.findall('./world/model'):
            if model.findtext('static') != 'false':
                continue
            name = model.get('name');key = name.split('_')[0]
            spec = inventory.data['objects'][inventory.data['cells'][key]['object_id']]
            x, y, z, *_ = map(float, model.findtext('pose').split())
            expected[name] = {'cell': key, 'shape': spec['shape'], 'spec': spec, 'xy': [x, y],
                              'surface_z': z - spec['dimensions_m'][2] / 2 - 0.001}
            history[name] = deque(maxlen=4000)
            def receive(msg, name=name):
                stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
                p, q = msg.position, msg.orientation
                with lock:
                    history[name].append((stamp, [p.x, p.y, p.z, q.x, q.y, q.z, q.w]))
            if not node.subscribe(Pose, '/model/' + name + '/pose', receive):
                raise RuntimeError('Nesne konumuna abone olunamadı: ' + name)
        if not expected:
            raise InventoryError('Denge testi için en az bir nesne gerekli.')
        def stats(msg):
            with lock:clock[0] = msg.sim_time.sec + msg.sim_time.nsec * 1e-9
        node.subscribe(WorldStatistics, '/world/fr3_object_preview/stats', stats)
        reached = False
        with (directory / 'gazebo.log').open('w') as log:
            process = subprocess.Popen(['gz', 'sim', '-r', '-s', str(path)],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                deadline = time.monotonic() + 60
                while time.monotonic() < deadline and process.poll() is None:
                    with lock:
                        reached = clock[0] is not None and clock[0] >= args.seconds
                    if reached:break
                    time.sleep(0.05)
            finally:
                for sig, wait in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
                    try:os.killpg(process.pid, sig)
                    except ProcessLookupError:break
                    try:process.wait(timeout=wait);break
                    except subprocess.TimeoutExpired:continue
        with lock:snapshots = {key: list(value) for key, value in history.items()}
        rows = []
        for name, info in expected.items():
            samples = [(stamp, pose) for stamp, pose in snapshots[name]
                       if args.seconds - 2 <= stamp <= args.seconds]
            metrics = [pose_metrics(info['spec'], pose, info['xy'], info['surface_z']) for _, pose in samples]
            stamps = sorted({stamp for stamp, _ in samples})
            max_gap = max((b-a for a, b in zip(stamps, stamps[1:])), default=float('inf'))
            sufficient = (len(samples) >= 20 and samples[-1][0] - samples[0][0] >= 1.8 and
                          samples[-1][0] >= args.seconds - 0.2 and len(stamps) >= 20 and max_gap <= 0.2)
            maxima = {key: max((abs(m[key]) for m in metrics), default=None)
                      for key in ('xy_error_mm', 'bottom_gap_mm', 'tilt_deg')}
            z_span = 1000*(max(p[2] for _, p in samples)-min(p[2] for _, p in samples)) if samples else None
            passed = (reached and sufficient and maxima['xy_error_mm'] <= 1.0 and
                      maxima['bottom_gap_mm'] <= 0.5 and maxima['tilt_deg'] <= 1.0 and z_span <= 0.2)
            row = {'model': name, 'cell': info['cell'], 'shape': info['shape'], 'passed': bool(passed),
                   'samples': len(samples), **maxima, 'vertical_span_mm': z_span}
            row['max_sample_gap_s'] = max_gap if len(stamps) > 1 else None
            rows.append(row);print(json.dumps(row, ensure_ascii=False), flush=True)
        result = {'passed': reached and all(r['passed'] for r in rows), 'simulation_seconds': args.seconds,
                  'measurement_window_seconds': 2, 'input_sha256': hashlib.sha256(raw).hexdigest(),
                  'candidate_parameters': {'mass_kg_each': 0.05, 'friction': 1.0, 'spawn_gap_m': 0.001},
                  'limits': {'xy_error_mm': 1.0, 'bottom_gap_mm': 0.5, 'tilt_deg': 1.0,
                             'vertical_span_mm': 0.2, 'max_sample_gap_s': 0.2},
                  'scope': 'resting under gravity only; no grasp, pushing or transfer validation', 'objects': rows}
        (directory / 'results.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
        print(f"{'PASSED' if result['passed'] else 'FAILED'}: {directory / 'results.json'}")
        return 0 if result['passed'] else 1
    except (OSError, ValueError, RuntimeError) as error:
        print(f'Fizik kontrolü tamamlanamadı: {error}')
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
