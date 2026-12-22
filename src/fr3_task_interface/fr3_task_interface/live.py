"""Add sequential transfers to a running Gazebo session."""
import hashlib
import json
import subprocess
import tempfile
import time
from pathlib import Path
from uuid import uuid4

from .inventory import Inventory, InventoryError, parse_cell
from .objects import transfer_profile
from .simulation import simulation_process
from .storage import write_json


def wait_until_idle(process, report, digest, request_id=None):
    while True:
        running = process.poll() is None
        if report.exists():
            status = json.loads(report.read_text(encoding='utf-8'))
            if status['input_sha256'] != digest:
                raise InventoryError('Simülasyon raporu başlangıç kaydıyla uyuşmuyor.')
            if status['status'] == 'failed':
                raise InventoryError(status['failure'])
            if running and status['status'] == 'idle' and status.get('request_id') == request_id:
                return status
        if not running:
            break
        time.sleep(.25)
    raise InventoryError(f'Gazebo görev bekleme durumuna ulaşmadan kapandı. Kayıt: {report.parent / "run.log"}')


def run_live(store, show_inventory, *, headless=False, reuse_shelf_route=False,
             reduce_table_timing_points=False):
    saved = store.read()
    if saved.data['needs_reconciliation'] or any(t['status'] == 'running' for t in saved.data['tasks']):
        raise InventoryError('Önce raf kaydının fiziksel durumu doğrulanmalı.')
    prepared = [t for t in saved.data['tasks'] if t['status'] == 'prepared']
    if not prepared:
        raise InventoryError('Oturumu başlatmak için önce bir görev hazırla.')
    for task in prepared:
        try:
            transfer_profile(saved.data['objects'][task['object_id']])
        except ValueError as error:
            raise InventoryError(str(error)) from error
    folder = Path(tempfile.mkdtemp(dir=store.path.parent, prefix='live_transfer_'))
    snapshot, report = folder / 'input.json', folder / 'report.json'
    write_json(snapshot, saved.data)
    digest = hashlib.sha256(snapshot.read_bytes()).hexdigest()
    command = [
        'ros2', 'launch', 'fr3_object_pick_test', 'prism_queue_sequential.launch.py',
        f'state:={snapshot}', f'report:={report}', 'live:=true',
        f'headless:={str(headless).lower()}',
        f'reuse_checked_shelf_route:={str(reuse_shelf_route).lower()}',
        f'reduce_table_timing_points:={str(reduce_table_timing_points).lower()}',
    ]
    log_path = folder / 'run.log'
    print(f'Gazebo oturum kaydı — {log_path}', flush=True)
    print('Hazır görevler çalışıyor. Sonuç doğrulanınca yeni görev girebilirsin.', flush=True)
    request_id = None
    with log_path.open('w', encoding='utf-8') as output, simulation_process(command, output) as process:
        while True:
            status = wait_until_idle(process, report, digest, request_id)
            if status.get('request_error'):
                print(f"İşlem yapılmadı: {status['request_error']}")
            else:
                final = Inventory(json.loads(report.with_suffix('.state.json').read_text(encoding='utf-8')))
                final.validate()
                def commit(current):
                    if current.data != saved.data:
                        raise InventoryError(f'Raf kaydı başka bir işlemde değişti. Doğrulanan sonuç: {report}')
                    current.data = final.data
                store.update(commit)
                saved = final
                print(f"Bu oturumda doğrulanan aktarım sayısı — {status['completed']}")
                show_inventory(saved)
            while True:
                source = input('Raf 1 kaynak bölme (oturumu kapatmak için Enter): ').strip()
                if not source:
                    write_json(folder / 'request.json', {'close': True})
                    try:
                        returncode = process.wait(timeout=30)
                    except subprocess.TimeoutExpired as error:
                        raise InventoryError(f'Gazebo zamanında kapanmadı. Kayıt: {log_path}') from error
                    if returncode != 0:
                        raise InventoryError(f'Gazebo kapanışında hata. Kayıt: {log_path}')
                    return
                target = input('Raf 2 hedef bölme: ')
                try:
                    candidate = Inventory(saved.data)
                    task = candidate.prepare(parse_cell(source, 1), parse_cell(target, 2))
                    transfer_profile(candidate.data['objects'][task['object_id']])
                except (InventoryError, ValueError) as error:
                    print(f'İşlem yapılmadı: {error}')
                    continue
                if store.read().data != saved.data:
                    raise InventoryError('Raf kaydı başka bir işlemde değişti. Oturum kapatılıyor.')
                request_id = uuid4().hex
                write_json(folder / 'request.json', {'id': request_id, 'source': task['source'], 'target': task['target']})
                print('Aktarım çalışıyor. Yeni seçim için doğrulama bekleniyor.', flush=True)
                break
