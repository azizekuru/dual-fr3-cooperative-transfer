"""Exercise consecutive paired pickups in a private Gazebo session."""
import argparse
from contextlib import nullcontext
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile
import time

from fr3_task_interface.inventory import Inventory
from fr3_task_interface.objects import definition, transfer_profile


MIXED_PROFILES = ('prism60', 'cylinder40', 'cube40')


def combined_options(environment):
    """Use the tested motion settings only for the child running the queue."""
    child = environment.copy()
    for key in ('TWO_SPEED_ENTRY', 'GEOMETRY_REHEARSAL', 'NULLSPACE_FALLBACK',
                'LEFT_OBJECT_TIMING', 'DIRECT_RIGHT_APPROACH', 'REDUCE_ROUTE_TIMING',
                'OBJECT_TIMING'):
        child['FR3_' + key] = '1'
    for key in ('WRIST_TIMING', 'ACROSS_TIMING', 'ALIGN_TIMING', 'COMPACT_ROUTES',
                'PREWARM_GATE', 'ADAPTIVE_GATE', 'OMIT_IDLE_CONTACTS', 'IDLE',
                'PREVIEW_TRANSIT', 'TURN_TIMING', 'FINGERS', 'TWO_STEP', 'SEATING',
                'PICK_LIFT', 'EMPTY_RETREAT', 'SHELF_EXIT', 'ENTRY'):
        child['FR3_PROFILE_' + key] = '1'
    child.update(FR3_PROFILE_LIGHT_GUI='0', FR3_PROFILE_PREVIEW_ENTRY='0',
                 FR3_PROFILE_ALIGN='3')
    carry = '--carry-stage3' if child.get('FR3_MIXED_CARRY') == '1' else '--carry-scale-10'
    return child, ['--speed-stage1', carry, '--reduce-shelf-timing-points',
                   '--verify', 'fast', '--direct-prism', '--direct-cylinder',
                   '--direct-cube', '--paired-direct']


CELLS = tuple(f'r{row}c{col}' for row in range(1, 5) for col in range(1, 3))


def cells_argument(text):
    cells = tuple(c.strip() for c in text.split(',') if c.strip())
    if len(cells) != 3 or len(set(cells)) != 3 or any(c not in CELLS for c in cells):
        raise argparse.ArgumentTypeError(f'üç farklı bölme gerekli, seçenekler: {", ".join(CELLS)}')
    return cells


def prepare(mixed=False, full_rack=False, all_eight=False, lower_pair=False, chosen=None):
    full_rack = full_rack or all_eight or lower_pair or bool(chosen)
    mixed = mixed or full_rack
    data = Inventory.initial_state('mixed' if mixed else 'cubes')
    cells = tuple(chosen) if chosen else ('r3c1', 'r3c2', 'r2c1')
    for key, slot in data['cells'].items():
        if slot['object_id'] and (not full_rack or key[2:] in cells):
            del data['objects'][slot['object_id']]
            slot.update(state='empty', object_id=None)
    for index, cell in enumerate(cells, 1):
        profile = MIXED_PROFILES[index-1] if mixed else 'prism60'
        name = f'{profile.rstrip("0123456789")}_{index:02d}'
        data['objects'][name] = definition(profile)
        data['cells']['s1' + cell].update(state='occupied', object_id=name)
    if lower_pair:
        # Recreate the obstacles before tasks 5 and 6, without marking earlier
        # transfers successful or modifying a previous session.
        for cell in (*cells, 'r2c2'):
            slots = data['cells']
            slots['s1'+cell], slots['s2'+cell] = slots['s2'+cell], slots['s1'+cell]
        cells = ('r4c1', 'r4c2')
    inventory = Inventory(data)
    if all_eight:
        cells += ('r2c2', 'r4c1', 'r4c2', 'r1c1', 'r1c2')
    for cell in cells:
        inventory.prepare('s1' + cell, 's2' + cell)
    return inventory.data


def check(run, report, expected_count=3, pipeline=False, early_table=False, mixed=False, initial=None):
    status = json.loads(report.read_text())
    count = status['task_count']
    if mixed and tuple(t['object_profile'] for t in status['tasks'][:3]) != MIXED_PROFILES:
        raise ValueError('Karma görevde beklenen nesne sırası doğrulanamadı.')
    if (status['mode'] != 'paired_pickups' or count != expected_count or
            status.get('pipeline', False) is not pipeline or
            status.get('early_table', False) is not early_table or
            status['status'] != 'succeeded' or status['completed'] != count):
        raise ValueError(status.get('failure') or 'Görev kuyruğu tamamlanmadı.')
    if initial is not None:
        final = json.loads((run / 'state.json').read_text())
        if final['needs_reconciliation'] or len(status['tasks']) != expected_count or len(initial['tasks']) != expected_count:
            raise ValueError('Raf kaydı veya görev sayısı doğrulanamadı.')
        for task, actual in zip(initial['tasks'], status['tasks']):
            name = task['object_id']
            if (any(task[k] != actual[k] for k in ('object_id', 'source', 'target')) or
                    actual['object_profile'] != transfer_profile(initial['objects'][name]) or
                    final['cells'][task['source']]['state'] != 'empty' or
                    final['cells'][task['target']]['state'] != 'occupied' or
                    final['cells'][task['target']]['object_id'] != name):
                raise ValueError(f'{name} için raf sonucu görevle uyuşmuyor.')
    records = []
    phases = 8 if early_table else (6 if pipeline else 4)
    release_waits = []
    release_start = None
    starts, durations, waits = {}, [], []
    waiting = None
    first_stamp = last_stamp = None
    reliable = True
    holds = set()
    with (run / 'run.log').open() as stream:
        for line in stream:
            stamp = re.search(r'\[INFO\]\s+\[(\d+\.\d+)\]', line)
            if stamp:
                now = float(stamp.group(1))
                if first_stamp is None:
                    first_stamp = now
                if last_stamp is not None and now < last_stamp - 1:
                    reliable = False
                last_stamp = now
                start = re.search(r'PAIRED START: segment=(\d+)', line)
                if start:
                    starts[int(start.group(1))] = now
                if 'PRISM LEFT SOURCE READY:' in line:
                    waiting = now
                if 'PRISM LEFT RELEASE READY:' in line:
                    release_start = now
                if 'PRISM LEFT RELEASE PERMIT ACCEPTED:' in line and release_start is not None:
                    release_waits.append(now - release_start)
                    release_start = None
                if 'PRISM LEFT TABLE PERMIT ACCEPTED:' in line and waiting is not None:
                    waits.append(now - waiting)
                    waiting = None
            match = re.search(r'PAIRED PICKUP: left task (\d+), right task (\d+)', line)
            if match:
                records.append(('pair', *map(int, match.groups())))
            match = re.search(r'PAIRED HOLD: segment=(\d+)', line)
            if match:
                # Declared hold: one arm stands on purpose (direct left transit).
                holds.add(int(match.group(1)))
            match = re.search(r'PAIRED PASSED: segment=(\d+) overlap_samples=(\d+)', line)
            if match:
                segment, samples = map(int, match.groups())
                if samples < 3 and segment not in holds:
                    raise ValueError(f'{segment}. harekette yetersiz ortak hareket örneği.')
                records.append(('segment', segment))
                if stamp and segment in starts:
                    durations.append(now - starts[segment])
    # Zone-lock mode: the arms move independently; there are no paired
    # segments, only the task hand-overs. Transfers are verified as before.
    zone_lock = status.get('zone_lock') is True
    if zone_lock:
        phases = 0
    expected = []
    for index in range(count - 1):
        expected.append(('pair', index + 2, index + 1))
        expected.extend(('segment', index * phases + offset) for offset in range(phases))
    if records != expected:
        raise ValueError('Görev geçişleri veya ortak hareket kayıtları eksik ya da sırasız.')
    if first_stamp is not None and last_stamp - first_stamp > status['elapsed_s'] + 1:
        reliable = False
    reliable = reliable and all(0 <= t <= status['elapsed_s'] for t in durations + waits + release_waits)
    if early_table:
        events = [(e['stage'],e['task'],e['exit_code']) for e in status['stage_events']
                  if e['stage'] in ('table_approach','left_table_gate')]
        if events != [(stage,i,0) for i in range(1,count) for stage in ('table_approach','left_table_gate')]:
            raise ValueError('Masaya yaklaşma veya bırakma doğrulaması eksik.')
        if len(release_waits) != count-1 or len(waits) != count-1:
            raise ValueError('İzin süreleri eksik.')
        if reliable:
            print('Bırakma izni bekleme süreleri (s)', [round(t, 1) for t in release_waits])
    if zone_lock:
        print(f"{count}/{count} aktarım, {count - 1} geçiş doğrulandı (bölge kilidi: kollar bağımsız).")
    else:
        print(f"{count}/{count} aktarım, {count - 1} geçiş, {phases*(count-1)} ortak hareket doğrulandı.")
    if not reliable or sum(durations) > status['elapsed_s']:
        print('Kayıt saatleri görev süresiyle tutarsız. Ortak hareket süresi hesaplanamadı.')
    elif phases and len(durations) == phases*(count-1):
        print(f"Eşleştirilmiş aşamaların toplam süresi {sum(durations):.1f} saniye")
    if reliable and len(waits) == count-1 and min(waits) >= 0:
        print("Sol kolun masa izni bekleme süreleri (s)", [round(t, 1) for t in waits])
    print(f"Toplam süre {status['elapsed_s']:.1f} saniye")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--combined', action='store_true',
                        help='Birleşik hız profilini hızlı doğrulamayla kullan')
    parser.add_argument('--nvidia', action='store_true', help='WSL için NVIDIA grafik ön kontrolü')
    rack = parser.add_mutually_exclusive_group()
    rack.add_argument('--full-rack', action='store_true', help='sekiz dolu bölmeden üç nesne seç ve kalan beşini izle')
    rack.add_argument('--all-eight', action='store_true', help='sekiz nesneyi aynı numaralı hedeflere taşı')
    rack.add_argument('--bottom-three', action='store_true', help='r3c1, r3c2 ve en alt raftaki r4c1 nesnesini aynı hedeflere taşı')
    rack.add_argument('--cells', type=cells_argument, metavar='rXcY,rXcY,rXcY',
                      help='seçilen üç bölmedeki prizma, silindir ve küpü aynı numaralı hedeflere taşı (ör. r1c1,r1c2,r4c2)')
    rack.add_argument('--lower-pair', action='store_true', help='ilk dört hedef doluyken alt sıradaki küp ve prizmayı taşı')
    parser.add_argument('--mixed', action='store_true', help='prizma, silindir ve küple iki aşamalı masa iznini dene')
    parser.add_argument('--pipeline', action='store_true')
    parser.add_argument('--early-table', action='store_true', help='iki aşamalı masa iznini dene')
    args = parser.parse_args()
    if args.nvidia and args.headless:
        parser.error('--nvidia yalnızca grafik arayüzle kullanılabilir.')
    env = None
    if args.nvidia:
        from profile_pair import graphics_environment
        env, renderer = graphics_environment(True)
        if renderer:
            print('Grafik ön kontrolü —', renderer, flush=True)
    if args.combined:
        args.early_table = True
    if args.bottom_three:
        args.cells = ('r3c1', 'r3c2', 'r4c1')
    if args.full_rack or args.all_eight or args.cells:
        args.mixed = True
    if args.lower_pair and args.mixed:
        parser.error('--lower-pair kendi nesne sırasını kullanır.')
    if args.mixed or args.lower_pair:
        args.early_table = True
    if args.early_table:
        args.pipeline = True
    Path('log').mkdir(exist_ok=True)
    prefix = 'full_rack_' if args.full_rack else ('mixed_overlap_' if args.mixed else 'three_overlap_')
    if args.lower_pair:
        prefix = 'lower_pair_'
    run = Path(tempfile.mkdtemp(dir='log', prefix='eight_overlap_' if args.all_eight else ('bottom_three_' if args.bottom_three else ('cells_' + '_'.join(args.cells) + '_' if args.cells else prefix)))).resolve()
    state = run / 'state.json'
    data = prepare(args.mixed,args.full_rack,args.all_eight,args.lower_pair,args.cells)
    state.write_text(json.dumps(data, indent=2))
    print(f'Deneme klasörü {run}', flush=True)
    command = ['ros2', 'run', 'fr3_task_interface', 'task_menu', '--state', str(state),
               '--run-all', '--overlap', '--reuse-shelf-route', '--reduce-table-timing-points']
    if args.headless:
        command.append('--headless')
    if args.pipeline:
        command.append('--pipeline')
    if args.early_table:
        command.append('--early-table')
    if args.combined:
        env, options = combined_options(os.environ if env is None else env)
        command.extend(options)
        print('Birleşik hız profili açık — hızlı doğrulama', flush=True)
    watch = nullcontext(None)
    if args.full_rack:
        from idle_watch import observe
        watch = observe(run,data)
    start = time.monotonic()
    with watch as event, (run / 'run.log').open('w', buffering=1) as log, subprocess.Popen(
            command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env) as process:
        try:
            for line in process.stdout:
                log.write(line)
                if event:
                    event(line)
                if any(marker in line for marker in ('Gazebo görevi', 'PAIRED', 'PLACE PASSED', 'FAILED', 'GATE COMPLETE',
                                                     'QUEUE START', 'doğrulandı', 'İşlem yapılmadı', '[ERROR]')):
                    print(line, end='', flush=True)
        except KeyboardInterrupt:
            # The foreground ROS process receives the same Ctrl+C. Drain its
            # shutdown output so the child can finish cleaning up Gazebo.
            for line in process.stdout:
                log.write(line)
            raise
        result = process.wait()
        if args.combined:
            print(f'Geçen süre {time.monotonic()-start:.1f} s')
        if result:
            raise SystemExit(f'Deneme başarısız. Ayrıntılar {run}/run.log')
    report, = run.glob('simulation_runs/*/report.json')
    count = 2 if args.lower_pair else (8 if args.all_eight else 3)
    check(run, report, expected_count=count, pipeline=args.pipeline,
          early_table=args.early_table, mixed=args.mixed, initial=data)
    if os.environ.get('FR3_RELEASE_ON_SUPPORT') == '1':
        print('Erken bırakma kontrolü başlatılan görevler', json.loads(report.read_text()).get('early_release_tasks', []))

if __name__ == '__main__':
    main()
