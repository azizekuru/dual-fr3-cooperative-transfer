"""Run prepared menu tasks and commit verified Gazebo results."""
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
from uuid import uuid4

from .inventory import Inventory, InventoryError
from .objects import transfer_profile
from .storage import write_json


LAUNCH_TOKEN = 'FR3_GAZEBO_LAUNCH_TOKEN'


def detached_launch_processes(token):
    # The Gazebo GUI and server can create new process groups under ROS launch.
    marker = f'{LAUNCH_TOKEN}={token}'.encode()
    for entry in Path('/proc').iterdir():
        if entry.name.isdecimal():
            try:
                if marker in (entry / 'environ').read_bytes().split(b'\0'):
                    yield int(entry.name)
            except OSError:
                continue


def stop_detached_launch_processes(token):
    for sig in (signal.SIGTERM, signal.SIGKILL):
        processes = list(detached_launch_processes(token))
        if not processes:
            return
        for pid in processes:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                continue
        for _ in range(15):
            if not any(detached_launch_processes(token)):
                return
            time.sleep(.1)


def stop_launch_group(group):
    # ROS launch can exit after stopping the Gazebo wrapper while its server lives on.
    try:
        os.killpg(group, signal.SIGTERM)
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            os.killpg(group, 0)
            time.sleep(.1)
        os.killpg(group, signal.SIGKILL)
    except ProcessLookupError:
        return


@contextmanager
def simulation_process(command, output=None):
    token = uuid4().hex
    with subprocess.Popen(command, start_new_session=True, stdout=output,
                          stderr=subprocess.STDOUT if output is not None else None,
                          env={**os.environ, LAUNCH_TOKEN: token}) as launch:
        try:
            yield launch
        finally:
            if launch.poll() is None:
                try:
                    os.killpg(launch.pid, signal.SIGINT)
                    launch.wait(timeout=12)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass
            stop_launch_group(launch.pid)
            stop_detached_launch_processes(token)


def launch_simulation(command):
    with simulation_process(command) as launch:
        return launch.wait()


def run_prepared(store, task_id=None, *, headless=False, reuse_shelf_route=False,
                 reduce_table_timing_points=False, overlap=False, pipeline=False, early_table=False,
                 faster_shelf_transit=False,
                 reduce_shelf_timing_points=False, faster_free_motion=False, verify='full',
                 speed_stage1=False, faster_carry=False, direct_cube=False, direct_cylinder=False,
                 paired_direct=False, direct_prism=False, carry_stage3=False, carry_stage2=False,
                 carry_scale_10=False):
    if sum((faster_carry, carry_stage2, carry_stage3, carry_scale_10)) > 1:
        raise InventoryError('Tek bir taşıma profili seçin.')
    if paired_direct and not (pipeline and (direct_cube or direct_cylinder or direct_prism)):
        raise InventoryError('Eşzamanlı doğrudan rota için pipeline ve nesne seçimi gerekiyor.')
    if verify not in ('full', 'fast'):
        raise InventoryError('Gözlem modu full veya fast olmalı.')
    original = store.read()
    if original.data['needs_reconciliation'] or any(
            item['status'] == 'running' for item in original.data['tasks']):
        raise InventoryError('Önce raf kaydının fiziksel durumu doğrulanmalı.')
    tasks = [item for item in original.data['tasks'] if item['status'] == 'prepared' and
             (task_id is None or item['id'] == task_id)]
    if not tasks:
        raise InventoryError('Seçilen görev hazır durumda değil.' if task_id is not None else 'Hazır görev yok.')
    if overlap and len(tasks) < 2:
        raise InventoryError('İki kolu birlikte çalıştırmak için en az iki hazır görev gerekiyor.')
    if early_table and not pipeline:
        raise InventoryError('Erken masa yaklaşımı için --pipeline gerekiyor.')
    if pipeline and not overlap:
        raise InventoryError('Masaya paralel yaklaşma için çift kol modu gerekiyor.')
    steps = []
    for task in tasks:
        spec = original.data['objects'][task['object_id']]
        try:
            profile = transfer_profile(spec)
        except ValueError as error:
            raise InventoryError(f"{spec['label']}: {error}") from error
        if pipeline and profile not in ('prism60', 'cube40', 'cylinder40'):
            raise InventoryError('Bu deney prizma, küp ve silindir profillerini destekliyor.')
        steps.append((task, spec['label'], profile))
    expected_tasks = [{key: task[key] for key in ('id', 'object_id', 'source', 'target')}
                      | {'object_profile': profile} for task, _, profile in steps]

    runs = store.path.parent / 'simulation_runs'
    runs.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(dir=runs, prefix='transfer_'))
    snapshot, report = folder / 'input.json', folder / 'report.json'
    write_json(snapshot, original.data)
    digest = hashlib.sha256(snapshot.read_bytes()).hexdigest()
    for task, label, profile in steps:
        print(f"Gazebo görevi: {label} ({profile}) {task['source']} → {task['target']}", flush=True)
    print(f'Sonuç kaydı: {report}', flush=True)
    returncode = launch_simulation([
        'ros2', 'launch', 'fr3_object_pick_test', 'prism_queue_sequential.launch.py',
        f'state:={snapshot}', f'report:={report}',
        *([f'task_id:={task_id}'] if task_id is not None else []),
        *(['overlap:=true'] if overlap else []),
        *(['pipeline:=true'] if pipeline else []),
        *(['early_table:=true'] if early_table else []),
        'shutdown_on_success:=true', f'headless:={str(headless).lower()}',
        f'reuse_checked_shelf_route:={str(reuse_shelf_route).lower()}',
        *(['faster_shelf_transit:=true'] if faster_shelf_transit else []),
        *(['reduce_shelf_timing_points:=true'] if reduce_shelf_timing_points else []),
        *(['faster_free_motion:=true'] if faster_free_motion else []),
        *(['speed_stage1:=true'] if speed_stage1 else []),
        *(['faster_carry:=true'] if faster_carry else []),
        *(['carry_stage3:=true'] if carry_stage3 else []),
        *(['carry_stage2:=true'] if carry_stage2 else []),
        *(['carry_scale_10:=true'] if carry_scale_10 else []),
        *(['direct_cube:=true'] if direct_cube else []),
        *(['direct_cylinder:=true'] if direct_cylinder else []),
        *(['direct_prism:=true'] if direct_prism else []),
        *(['paired_direct:=true'] if paired_direct else []),
        f'verify:={verify}',
        f'reduce_table_timing_points:={str(reduce_table_timing_points).lower()}',
    ])
    if not report.exists():
        raise InventoryError('Gazebo doğrulaması başlamadı. Ayrıntı için yukarıdaki başlatma çıktısına bak.')
    try:
        status = json.loads(report.read_text(encoding='utf-8'))
        final = json.loads(report.with_suffix('.state.json').read_text(encoding='utf-8'))
        if (returncode or status['status'] != 'succeeded' or status['completed'] != len(tasks) or
                (status.get('mode') == 'paired_pickups') != overlap or
                status.get('pipeline', False) is not pipeline or
                status.get('early_table', False) is not early_table or
                status['input_sha256'] != digest or status['tasks'] != expected_tasks or
                status.get('reuse_checked_shelf_route', False) != reuse_shelf_route or
                status.get('faster_shelf_transit', False) is not faster_shelf_transit or
                status.get('reduce_shelf_timing_points', False) is not reduce_shelf_timing_points or
                status.get('faster_free_motion', False) is not faster_free_motion or
                status.get('speed_stage1', False) is not speed_stage1 or
                status.get('faster_carry', False) is not faster_carry or
                status.get('carry_stage3', False) is not carry_stage3 or
                status.get('carry_stage2', False) is not carry_stage2 or
                status.get('carry_scale_10', False) is not carry_scale_10 or
                status.get('direct_cube', False) is not direct_cube or
                status.get('direct_cylinder', False) is not direct_cylinder or
                status.get('direct_prism', False) is not direct_prism or
                status.get('paired_direct', False) is not paired_direct or
                status.get('verify', 'full') != verify or
                status.get('reduce_table_timing_points', False) != reduce_table_timing_points):
            raise ValueError(status.get('failure') or 'Başarı doğrulanamadı')
        verified = Inventory(original.data)
        session = status['session_id']
        for task in tasks:
            verified.start(task['id'], session)
            verified.succeed(task['id'], session, source_empty=True, target_object_id=task['object_id'])
        if final != verified.data:
            raise ValueError('Sahne sonucu beklenen nesne ve bölmelerle uyuşmuyor')
    except (OSError, ValueError, TypeError, KeyError) as error:
        raise InventoryError(f'Simülasyon sonucu raf kaydına alınamadı ({error}). Rapor: {report}') from error

    def commit(current):
        if current.data != original.data:
            raise InventoryError(f'Raf kaydı koşu sırasında değişti. Doğrulanan simülasyon sonucu: {report}')
        current.data = verified.data

    store.update(commit)
    for task in tasks:
        print(f"Aktarım doğrulandı. {task['source']} boş, {task['target']} dolu.")
    elapsed = status.get('elapsed_s')
    if isinstance(elapsed, (int, float)) and 0 <= elapsed < float('inf'):
        minutes, seconds = divmod(round(elapsed, 1), 60)
        clock = status.get('clock_elapsed_s')
        if isinstance(clock, (int, float)) and abs(clock-elapsed) > max(2, elapsed*.01):
            print(f'{len(tasks)} aktarım tamamlandı. Saatler tutarsız. '
                  f'Geçen süre sayacı {elapsed:.1f} sn, sistem saati {clock:.1f} sn. '
                  'Bu koşuyu hız karşılaştırmasında kullanma.')
        else:
            print(f'{len(tasks)} aktarım tamamlandı. Toplam süre {int(minutes)} dakika {seconds:.1f} saniye.')
