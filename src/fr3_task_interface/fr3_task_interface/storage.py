"""Atomic JSON persistence with a per-operation Linux/WSL process lock."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import tempfile

from .inventory import Inventory, InventoryError
from .objects import geometry


def write_json(path, data):
    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(prefix=path.name + '.', dir=path.parent)
    try:
        with os.fdopen(descriptor, 'w', encoding='utf-8') as stream:
            json.dump(data, stream, ensure_ascii=False, indent=2)
            stream.write('\n');stream.flush();os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


class StateStore:
    def __init__(self, path, initial_profile=None):
        self.path = Path(path).expanduser().resolve()
        self.initial_profile = initial_profile

    @contextmanager
    def _locked(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with open(str(self.path) + '.lock', 'a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise InventoryError('Raf kaydı başka bir işlemde açık; tekrar dene.') from error
            try:
                yield
            finally:
                fcntl.flock(lock, fcntl.LOCK_UN)

    def _load(self):
        if not self.path.exists():
            return Inventory(Inventory.initial_state(self.initial_profile or 'cubes'))
        try:
            inventory = Inventory(json.loads(self.path.read_text(encoding='utf-8')))
            if self.initial_profile and inventory.data.get('initial_profile', 'cubes') != self.initial_profile:
                raise InventoryError('Bu kayıt farklı profille oluşturulmuş; yeni profil için ayrı --state yolu kullan.')
            return inventory
        except (json.JSONDecodeError, UnicodeError) as error:
            raise InventoryError('Raf kaydı bozuk; üzerine yazılmadı.') from error

    def read(self):
        with self._locked():
            inventory = self._load()
            if not self.path.exists():
                write_json(self.path, inventory.data)
            return inventory

    def update(self, operation):
        with self._locked():
            inventory = self._load()
            result = operation(inventory)
            inventory.validate()
            write_json(self.path, inventory.data)
            return result

    def export_requests(self, path):
        destination = Path(path).expanduser().resolve()
        if destination.suffix.lower() != '.json':
            raise InventoryError('Dosya adı .json ile bitmeli (ör. requests.json). '
                                 'Varsayılan yere kaydetmek için dosya sorusunda Enter’a bas.')
        if destination in (self.path, Path(str(self.path) + '.lock')):
            raise InventoryError('Görev dosyası raf kaydının üzerine yazamaz.')
        inventory = self.read()
        requests = []
        for task in inventory.data['tasks']:
            if task['status'] != 'prepared':
                continue
            def address(key):
                return {'shelf': int(key[1]), 'row': int(key[3]), 'col': int(key[5])}
            requests.append({'task_id': task['id'], 'object_id': task['object_id'],
                             'object': {**inventory.data['objects'][task['object_id']],
                                        'geometry': geometry(inventory.data['objects'][task['object_id']]),
                                        'grasp_validation': 'not_validated'},
                             'source': address(task['source']), 'target': address(task['target'])})
        if (inventory.data['needs_reconciliation'] or
                any(t['status'] == 'running' for t in inventory.data['tasks'])):
            raise InventoryError('Dışa aktarmadan önce fiziksel raf durumu doğrulanmalı.')
        write_json(destination, {
            'protocol_version': 2, 'mode': 'prepare_only', 'execution_enabled': False,
            'inventory_revision': inventory.data['revision'],
            'scene_synchronization_required': True,
            'objects': inventory.data['objects'], 'cells': inventory.data['cells'],
            'requests': requests,
        })
        return len(requests)
