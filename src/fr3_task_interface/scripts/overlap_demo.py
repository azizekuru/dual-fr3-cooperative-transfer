"""Exercise consecutive paired pickups in a private Gazebo session."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

from fr3_task_interface.inventory import Inventory
from fr3_task_interface.objects import definition


def prepare():
    data = Inventory.initial_state()
    data['objects'].clear()
    for cell in data['cells'].values():
        cell.update(state='empty', object_id=None)
    cells = ('r3c1', 'r3c2', 'r2c1')
    for index, cell in enumerate(cells, 1):
        name = f'prism_{index:02d}'
        data['objects'][name] = definition('prism60')
        data['cells']['s1' + cell].update(state='occupied', object_id=name)
    inventory = Inventory(data)
    for cell in cells:
        inventory.prepare('s1' + cell, 's2' + cell)
    return inventory.data


def check(run, report, expected_count=3, pipeline=False, early_table=False):
    status = json.loads(report.read_text())
    count = status['task_count']
    if (status['mode'] != 'paired_pickups' or count != expected_count or
            status.get('pipeline', False) is not pipeline or
            status.get('early_table', False) is not early_table or
            status['status'] != 'succeeded' or status['completed'] != count):
        raise ValueError(status.get('failure') or 'Görev kuyruğu tamamlanmadı.')
    records = []
    phases = 8 if early_table else (6 if pipeline else 4)
    release_waits = []
    release_start = None
    starts, durations, waits = {}, [], []
    waiting = None
    with (run / 'run.log').open() as stream:
        for line in stream:
            stamp = re.search(r'\[INFO\]\s+\[(\d+\.\d+)\]', line)
            if stamp:
                now = float(stamp.group(1))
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
            match = re.search(r'PAIRED PASSED: segment=(\d+) overlap_samples=(\d+)', line)
            if match:
                segment, samples = map(int, match.groups())
                if samples < 3:
                    raise ValueError(f'{segment}. harekette yetersiz ortak hareket örneği.')
                records.append(('segment', segment))
                if stamp and segment in starts:
                    durations.append(now - starts[segment])
    expected = []
    for index in range(count - 1):
        expected.append(('pair', index + 2, index + 1))
        expected.extend(('segment', index * phases + offset) for offset in range(phases))
    if records != expected:
        raise ValueError('Görev geçişleri veya ortak hareket kayıtları eksik ya da sırasız.')
    if early_table:
        events = [(e['stage'],e['task'],e['exit_code']) for e in status['stage_events']
                  if e['stage'] in ('table_approach','left_table_gate')]
        if events != [(stage,i,0) for i in range(1,count) for stage in ('table_approach','left_table_gate')]:
            raise ValueError('Masaya yaklaşma veya bırakma doğrulaması eksik.')
        if len(release_waits) != count-1 or len(waits) != count-1:
            raise ValueError('İzin süreleri eksik.')
        print('Bırakma izni bekleme süreleri (s)', [round(t, 1) for t in release_waits])
    print(f"{count}/{count} aktarım, {count - 1} geçiş, {phases*(count-1)} ortak hareket doğrulandı.")
    if len(durations) == phases*(count-1) and min(durations) >= 0:
        print(f"Eşleştirilmiş aşamaların toplam süresi {sum(durations):.1f} saniye")
    if len(waits) == count-1 and min(waits) >= 0:
        print("Sol kolun masa izni bekleme süreleri (s)", [round(t, 1) for t in waits])
    print(f"Toplam süre {status['elapsed_s']:.1f} saniye")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--pipeline', action='store_true')
    parser.add_argument('--early-table', action='store_true', help='iki aşamalı masa iznini dene')
    args = parser.parse_args()
    if args.early_table:
        args.pipeline = True
    Path('log').mkdir(exist_ok=True)
    run = Path(tempfile.mkdtemp(dir='log', prefix='three_overlap_')).resolve()
    state = run / 'state.json'
    state.write_text(json.dumps(prepare(), indent=2))
    print(f'Deneme klasörü {run}', flush=True)
    command = ['ros2', 'run', 'fr3_task_interface', 'task_menu', '--state', str(state),
               '--run-all', '--overlap', '--reuse-shelf-route', '--reduce-table-timing-points']
    if args.headless:
        command.append('--headless')
    if args.pipeline:
        command.append('--pipeline')
    if args.early_table:
        command.append('--early-table')
    with (run / 'run.log').open('w', buffering=1) as log, subprocess.Popen(
            command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as process:
        try:
            for line in process.stdout:
                log.write(line)
                if any(marker in line for marker in ('PAIRED', 'PLACE PASSED', 'FAILED', 'GATE COMPLETE',
                                                     'QUEUE START', 'doğrulandı', 'İşlem yapılmadı', '[ERROR]')):
                    print(line, end='', flush=True)
        except KeyboardInterrupt:
            # The foreground ROS process receives the same Ctrl+C. Drain its
            # shutdown output so the child can finish cleaning up Gazebo.
            for line in process.stdout:
                log.write(line)
            raise
        if process.wait():
            raise SystemExit(f'Deneme başarısız. Ayrıntılar {run}/run.log')
    report, = run.glob('simulation_runs/*/report.json')
    check(run, report, pipeline=args.pipeline, early_table=args.early_table)


if __name__ == '__main__':
    main()
