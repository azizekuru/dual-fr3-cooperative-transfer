"""Read-only Gazebo evidence for the five unselected source cells."""
import json
import math
import threading
import time
from contextlib import contextmanager


class IdleSample:
    def __init__(self, cell, name):
        self.cell = cell
        self.name = name
        self.board = f'shelf_1_prototype_{4-int(cell[3])}_collision'
        self.initial = None
        self.drift_mm = 0.
        self.poses = self.supports = 0
        self.unexpected = None
        self.last = {}
        self.gap_s = 0.

    def mark(self, kind, stamp):
        if kind in self.last:
            self.gap_s = max(self.gap_s, stamp-self.last[kind])
        self.last[kind] = stamp

    def pose(self, xyz, stamp, active):
        if not all(math.isfinite(v) for v in xyz):
            self.unexpected = 'invalid pose'
            return
        self.mark('pose',stamp)
        if not active:
            self.initial = xyz
        elif self.initial is not None:
            self.poses += 1
            self.drift_mm = max(self.drift_mm, 1000*math.dist(xyz,self.initial))

    def contact(self, a, b, stamp, active):
        if b.startswith(self.name+'::'):
            a,b = b,a
        if not a.startswith(self.name+'::') or self.board not in b:
            if active:
                self.unexpected = [a,b]
            return
        self.mark('support',stamp)
        if active:
            self.supports += 1

    def fresh(self, now):
        return len(self.last)==2 and all(0 <= now-t < 1 for t in self.last.values())


@contextmanager
def observe(run, data):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import PoseStamped
    from ros_gz_interfaces.msg import Contacts

    selected = {task['source'] for task in data['tasks']}
    items = [IdleSample(key,v['object_id']) for key,v in data['cells'].items()
             if key.startswith('s1') and key not in selected and v['object_id']]
    if len(items)!=5:
        raise ValueError('Beş komşu nesne bekleniyor.')
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('full_rack_observer')
    active = done = False
    stopping = threading.Event()
    errors = []

    def pose(msg,item):
        p = msg.pose.position
        if not done:
            item.pose((p.x,p.y,p.z),time.monotonic(),active)

    def contacts(msg,item):
        if not done:
            now = time.monotonic()
            for c in msg.contacts:
                item.contact(c.collision1.name,c.collision2.name,now,active)

    def listen():
        try:
            while not stopping.is_set():
                rclpy.spin_once(node,timeout_sec=.1)
        except Exception as exc:
            errors.append(str(exc))

    def event(line):
        nonlocal active,done
        if 'QUEUE SCENE VERIFIED: 8 distinct physical objects' not in line:
            return
        now = time.monotonic()
        if active:
            done = True
        else:
            active = True
        for item in items:
            if not item.fresh(now):
                errors.append(f'{item.cell} eksik sensör verisi')

    thread = threading.Thread(target=listen)
    try:
        for item in items:
            prefix = f'/objects/{item.name}'
            node.create_subscription(PoseStamped,prefix+'/pose',lambda m,i=item:pose(m,i),qos_profile_sensor_data)
            node.create_subscription(Contacts,prefix+'/contacts',lambda m,i=item:contacts(m,i),qos_profile_sensor_data)
        thread.start()
        yield event
    finally:
        stopping.set()
        if thread.is_alive():
            thread.join()
        node.destroy_node()
        rclpy.shutdown()
        for item in items:
            if item.unexpected or item.drift_mm>=3 or not item.poses or not item.supports or item.gap_s>=1:
                errors.append(f'{item.cell} temas, konum veya veri sürekliliği kontrolü geçmedi')
        if not done:
            errors.append('Başlangıç ve bitiş kontrolleri tamamlanmadı.')
        (run/'neighbors.json').write_text(json.dumps(dict(errors=errors,objects=[vars(i) for i in items]),
                                                     ensure_ascii=False,indent=2))
    if errors:
        raise SystemExit(f'Komşu doğrulaması başarısız: {errors}. Ayrıntılar {run}/neighbors.json')
    print(f'5/5 komşu doğrulandı. Ölçülen en büyük yer değiştirme {max(i.drift_mm for i in items):.3f} mm')
