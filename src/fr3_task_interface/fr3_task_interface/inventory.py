"""Logical inventory and transfer lifecycle, independent of ROS and motion planning."""
import copy
import math
import re
import uuid
from .objects import MIXED, definition, validate_object


class InventoryError(ValueError):
    """An invalid selection or an inconsistent execution result."""


def cell_key(shelf, row, col):
    if (type(shelf) is not int or type(row) is not int or type(col) is not int or
            shelf not in (1, 2) or row not in range(1, 5) or col not in (1, 2)):
        raise InventoryError('Raf 1–2, satır 1–4 ve sütun 1–2 aralığında olmalı.')
    return f's{shelf}r{row}c{col}'


def parse_cell(text, shelf):
    match = re.fullmatch(r'r([1-4])c([12])', text.strip().lower())
    if not match:
        raise InventoryError('Bölmeyi r3c1 biçiminde gir: satır 1–4, sütun 1–2.')
    return cell_key(shelf, int(match[1]), int(match[2]))


CELLS = tuple(cell_key(s, r, c) for s in (1, 2) for r in range(1, 5) for c in (1, 2))
ACTIVE = ('prepared', 'running')


class Inventory:
    def __init__(self, data=None):
        self.data = copy.deepcopy(data) if data is not None else self.initial_state()
        self.validate()

    @staticmethod
    def initial_state(profile='cubes'):
        if profile not in ('cubes', 'mixed'):
            raise InventoryError('Başlangıç profili cubes veya mixed olmalı.')
        objects, cells = {}, {}
        for key in CELLS:
            obj = 'cube_' + key[2:] if key.startswith('s1') else None
            if obj:
                index = len(objects)
                spec = definition(MIXED[index] if profile == 'mixed' else 'cube40')
                if profile == 'mixed':
                    obj = 'object_' + key[2:]
                spec['label'] += f' {index + 1}'
                objects[obj] = spec
            cells[key] = {'state': 'occupied' if obj else 'empty', 'object_id': obj}
        return {'schema_version': 1, 'initial_profile': profile, 'revision': 0, 'needs_reconciliation': False,
                'objects': objects, 'cells': cells, 'tasks': []}

    def validate(self):
        d = self.data
        try:
            if (type(d['schema_version']) is not int or d['schema_version'] != 1 or
                    not isinstance(d['cells'], dict) or set(d['cells']) != set(CELLS)):
                raise InventoryError('Desteklenmeyen veya eksik raf kaydı.')
            if not isinstance(d['objects'], dict) or not isinstance(d['tasks'], list):
                raise InventoryError('Nesne veya görev listesi geçersiz.')
            for obj, spec in d['objects'].items():
                try:
                    validate_object(spec)
                except ValueError as error:
                    raise InventoryError(str(error)) from error
                if (not isinstance(obj, str) or not obj or not isinstance(spec, dict) or
                        not isinstance(spec['label'], str) or not spec['label'].strip() or
                        not isinstance(spec['shape'], str) or not spec['shape'].strip() or
                        not isinstance(spec['dimensions_m'], list) or len(spec['dimensions_m']) != 3 or
                        any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
                            for v in spec['dimensions_m'])):
                    raise InventoryError('Nesne etiketi, şekli veya boyutları geçersiz.')
            if type(d['revision']) is not int or d['revision'] < 0:
                raise InventoryError('Geçersiz kayıt sürümü.')
            if type(d['needs_reconciliation']) is not bool:
                raise InventoryError('Geçersiz doğrulama durumu.')
            seen = set()
            for cell in d['cells'].values():
                state, obj = cell['state'], cell['object_id']
                if state not in ('empty', 'occupied', 'unknown'):
                    raise InventoryError('Geçersiz bölme durumu.')
                if state == 'occupied':
                    if obj not in d['objects'] or obj in seen:
                        raise InventoryError('Nesne eksik veya iki bölmede birden kayıtlı.')
                    seen.add(obj)
                elif obj is not None:
                    raise InventoryError('Boş/belirsiz bölmeye nesne atanamaz.')
            task_ids, reserved = set(), set()
            running = []
            for task in d['tasks']:
                if task['id'] in task_ids or task['status'] not in (
                        'prepared', 'running', 'succeeded', 'failed', 'cancelled'):
                    raise InventoryError('Geçersiz/tekrarlanan görev kaydı.')
                task_ids.add(task['id'])
                if (task['source'] not in CELLS or task['target'] not in CELLS or
                        not task['source'].startswith('s1') or
                        not task['target'].startswith('s2') or task['object_id'] not in d['objects']):
                    raise InventoryError('Geçersiz görev bölmesi veya nesnesi.')
                if task['status'] in ACTIVE:
                    pair = {task['source'], task['target']}
                    if pair & reserved:
                        raise InventoryError('Bir bölme birden çok göreve ayrılmış.')
                    reserved.update(pair)
                if task['status'] == 'prepared':
                    if (d['cells'][task['source']]['object_id'] != task['object_id'] or
                            d['cells'][task['target']]['state'] != 'empty'):
                        raise InventoryError('Hazır görev raf kaydıyla uyuşmuyor.')
                if task['status'] == 'running':
                    running.append(task)
                    if (not task.get('scene_id') or
                            any(d['cells'][k]['state'] != 'unknown'
                                for k in (task['source'], task['target']))):
                        raise InventoryError('Çalışan görevde sahne/bölme kaydı uyuşmuyor.')
            if len(running) > 1:
                raise InventoryError('Aynı anda yalnızca bir aktarım çalışabilir.')
            if running and not d['needs_reconciliation'] and set(d['objects']) - seen != {
                    running[0]['object_id']}:
                raise InventoryError('Çalışan görevin dışındaki nesne konumları kaybolmuş.')
            if (set(d['objects']) - seen and not running and not d['needs_reconciliation']):
                raise InventoryError('Nesne konumu doğrulanmadan kayıttan çıkarılmış.')
            if any(c['state'] == 'unknown' for c in d['cells'].values()) and not (
                    running or d['needs_reconciliation']):
                raise InventoryError('Belirsiz bölmeler fiziksel doğrulama gerektirir.')
        except (KeyError, TypeError) as error:
            raise InventoryError('Raf kaydı okunamıyor; mevcut dosya korunuyor.') from error

    def reservations(self):
        return {key: t['id'] for t in self.data['tasks'] if t['status'] in ACTIVE
                for key in (t['source'], t['target'])}

    def set_object_definition(self, cell, catalog_key):
        self.validate()
        if (self.data['needs_reconciliation'] or
                any(t['status'] not in ('prepared', 'cancelled') for t in self.data['tasks'])):
            raise InventoryError('Nesne tanımları yalnızca fiziksel aktarım başlamadan değiştirilebilir.')
        if cell not in CELLS or self.data['cells'][cell]['state'] != 'occupied':
            raise InventoryError('Nesne tanımı için dolu bir bölme seç.')
        if cell in self.reservations():
            raise InventoryError('Önce bu nesneye ayrılmış görevi iptal et.')
        try:
            spec = definition(catalog_key)
        except ValueError as error:
            raise InventoryError(str(error)) from error
        obj = self.data['cells'][cell]['object_id']
        self.data['objects'][obj] = spec
        self.data['revision'] += 1

    def prepare(self, source, target):
        self.validate()
        d = self.data
        if d['needs_reconciliation']:
            raise InventoryError('Önce fiziksel raf durumu yeniden doğrulanmalı.')
        if source not in CELLS or target not in CELLS:
            raise InventoryError('Geçersiz bölme.')
        if not source.startswith('s1') or not target.startswith('s2'):
            raise InventoryError('Bu aşamada aktarım yönü raf 1 → raf 2.')
        if source in self.reservations() or target in self.reservations():
            raise InventoryError('Seçilen bölme başka bir göreve ayrılmış.')
        if d['cells'][source]['state'] != 'occupied':
            raise InventoryError('Kaynak bölme dolu ve doğrulanmış olmalı.')
        if d['cells'][target]['state'] != 'empty':
            raise InventoryError('Hedef bölme boş ve doğrulanmış olmalı.')
        task = {'id': uuid.uuid4().hex, 'source': source, 'target': target,
                'object_id': d['cells'][source]['object_id'], 'status': 'prepared'}
        d['tasks'].append(task);d['revision'] += 1
        return copy.deepcopy(task)

    def _task(self, task_id, status):
        task = next((t for t in self.data['tasks'] if t['id'] == task_id), None)
        if task is None or task['status'] != status:
            raise InventoryError('Görev bulunamadı veya bu işlem için uygun durumda değil.')
        return task

    def cancel(self, task_id):
        task = self._task(task_id, 'prepared')
        task['status'] = 'cancelled';self.data['revision'] += 1

    def start(self, task_id, scene_id):
        self.validate()
        task = self._task(task_id, 'prepared')
        if (not isinstance(scene_id, str) or not scene_id.strip() or
                self.data['needs_reconciliation'] or
                any(t['status'] == 'running' for t in self.data['tasks'])):
            raise InventoryError('Sahne doğrulanmalı; aynı anda yalnızca bir görev çalışabilir.')
        task.update(status='running', scene_id=scene_id)
        for key in (task['source'], task['target']):
            self.data['cells'][key] = {'state': 'unknown', 'object_id': None}
        self.data['revision'] += 1

    def succeed(self, task_id, scene_id, *, source_empty, target_object_id):
        task = self._task(task_id, 'running')
        if (scene_id != task['scene_id'] or source_empty is not True or
                target_object_id != task['object_id']):
            raise InventoryError('Başarı için aynı sahnede kaynak boş ve doğru nesne hedefte doğrulanmalı.')
        self.data['cells'][task['source']] = {'state': 'empty', 'object_id': None}
        self.data['cells'][task['target']] = {'state': 'occupied', 'object_id': task['object_id']}
        task['status'] = 'succeeded';self.data['revision'] += 1

    def fail(self, task_id, scene_id, reason):
        task = self._task(task_id, 'running')
        if scene_id != task['scene_id'] or not isinstance(reason, str) or not reason.strip():
            raise InventoryError('Hata aynı sahneye ait olmalı ve nedeni belirtilmeli.')
        task.update(status='failed', failure=reason)
        self.data['needs_reconciliation'] = True;self.data['revision'] += 1
