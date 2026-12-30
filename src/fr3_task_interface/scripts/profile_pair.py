"""Profile coordinated transfers in a private state directory."""
import argparse
import csv
import json
import math
import os
import re
import subprocess
import tempfile
import threading
import time
from pathlib import Path

from fr3_task_interface.inventory import Inventory
from fr3_task_interface.objects import transfer_profile
from fr3_task_interface.storage import write_json


def valid_seed(values):
    return (isinstance(values, list) and len(values) == 7 and
            all(type(v) in (int, float) and -7 < v < 7 and math.isfinite(v) for v in values))


def load_seeds(path):
    if not path.exists():
        return {}
    try:
        data = json.loads(path.read_text())
        if isinstance(data, dict):
            return {key: values for key, values in data.items() if valid_seed(values)}
    except (OSError, ValueError):
        pass
    print('Duruş kaydı okunamadı. Normal arama kullanılacak.')
    return {}


def record_seed(line, keys, candidates):
    match = re.search(r'\[queue_left_(\d+)\]: PREGRASP SEED CANDIDATE: (.*)', line)
    if not match or not 0 < int(match[1]) < len(keys):
        return
    try:
        values = [float(v) for v in match[2].split()]
    except ValueError:
        return
    if valid_seed(values):
        candidates[keys[int(match[1])]] = values


def save_seeds(path, keys, candidates, successful):
    if not successful:
        return
    seeds = load_seeds(path)
    for key in keys[1:]:
        seeds.pop(key, None)
    seeds.update(candidates)
    write_json(path, seeds)


def pair_routes(cylinder_last=False, prism_first=False, trio=False):
    if trio:
        return pair_routes(prism_first=True) + (('cube', 's1r1c1', 's2r3c2'),)
    if prism_first:
        return (('prism', 's1r3c1', 's2r4c2'), ('cylinder', 's1r3c2', 's2r4c1'))
    routes = (('cylinder', 's1r3c2', 's2r4c1'), ('cube', 's1r1c1', 's2r4c2'))
    return routes[::-1] if cylinder_last else routes


def transitions_verified(transitions, task_count):
    if len(transitions) != task_count - 1:
        return False
    for i, transition in enumerate(transitions):
        if (transition['left'], transition['right']) != (i+2, i+1):
            return False
        if transition['segments'] != list(range(8*i, 8*i+8)):
            return False
    return True


def phase_rates(events, task_count):
    """Use scene checks and right-arm starts to delimit whole transfer phases."""
    marks = []
    for row in events:
        line = row['event']
        actor = re.search(r'\[queue_right_(\d+)\]: PRISM OBJECT BINDING:', line)
        if actor or 'QUEUE SCENE VERIFIED:' in line:
            if not row.get('sim_s'):
                return []
            marks.append((int(actor[1]) if actor else None,
                          float(row['monotonic_s']), float(row['sim_s'])))
    if [m[0] for m in marks] != [None, *range(task_count), None]:
        return []
    phases = []
    for i, (a, b) in enumerate(zip(marks, marks[1:])):
        wall, sim = b[1] - a[1], b[2] - a[2]
        if not (wall > 0 and sim > 0):
            return []
        label = ('ilk masaya aktarım' if i == 0 else 'son rafa aktarım'
                 if i == task_count else f'geçiş {i}→{i+1}')
        phases.append(dict(label=label, elapsed_s=wall, sim_s=sim, rtf=sim/wall))
    return phases


def fast_retreats_verified(plans, count):
    return all(plans.get(f'{arm}_{i}', {}).get('scale') == scale
               for arm, scale in (('left', .060), ('right', .045)) for i in range(count))


def fast_lifts_verified(lifts, count):
    for i in range(count):
        for arm in ('left', 'right'):
            plan = lifts.get(f'{arm}_{i}', {})
            if plan.get('scale') != .030 or 'max_drift_mm' not in plan:
                return False
    return True


def compact_routes_verified(profiles, count):
    return all(profiles.get(f'{arm}_{i}', {}).get('compact') is True
               for arm in ('left', 'right') for i in range(count))


def transit_metrics(lines):
    records = {}
    for line in lines:
        match = re.search(r'\[queue_right_(\d+)\]: TRANSIT PREVIEW (\w+): (.*)', line)
        if not match:
            continue
        task, event, detail = match.groups()
        record = records.setdefault(int(task), dict(checked=[], replan=[]))
        duration = re.search(r'wall=([\d.]+) s', detail)
        leg = re.match(r'leg=(\d+)', detail)
        if duration and event in ('READY', 'WAIT'):
            record['plan_s' if event == 'READY' else 'wait_s'] = float(duration[1])
        elif leg and event in ('CHECKED', 'REPLAN'):
            record[event.lower()].append(int(leg[1]))
        elif event == 'FALLBACK':
            record['fallback'] = detail
    return records


def preview_metrics(lines):
    tasks, segments = {}, {}
    for line in lines:
        if 'ENTRY PREVIEW' not in line and 'PAIRED ' not in line:
            continue
        segment = re.search(r'\[([\d.]+)\] \[paired_motion\]: PAIRED (START|PASSED): segment=(\d+)\b', line)
        if segment:
            segments.setdefault(int(segment[3]), {})[segment[2]] = float(segment[1])
        event = re.search(r'\[([\d.]+)\] \[queue_left_(\d+)\]: ENTRY PREVIEW (READY|REUSED|FALLBACK): (.*)', line)
        if not event:
            continue
        task = tasks.setdefault(int(event[2]), {})
        if event[3] == 'FALLBACK':
            task['fallback'] = event[4]
        elif (duration := re.match(r'(?:wall|check)=([\d.]+) s', event[4])):
            if event[3] == 'READY':
                task.update(end=float(event[1]), plan_s=float(duration[1]))
            else:
                task['check_s'] = float(duration[1])
    for index, task in tasks.items():
        pair = segments.get(8*(index-1), {})
        if 'end' in task and 'START' in pair and 'PASSED' in pair:
            task['overlap_s'] = max(0., min(task['end'], pair['PASSED']) -
                                    max(task['end']-task['plan_s'], pair['START']))
    return tasks


def turn_attempt(line):
    match = re.search(r'\[queue_right_(\d+)\]: RIGHT TURN REDUCED TIMING (PASSED|FALLBACK): (.*)', line)
    if not match:
        return None
    result = dict(task=int(match[1]), reduced=match[2]=='PASSED')
    sizes = re.match(r'raw=(\d+) input=(\d+) wall=([\d.]+) s', match[3])
    if sizes:
        result.update(raw=int(sizes[1]), timing_points=int(sizes[2]), wall_s=float(sizes[3]))
    else:
        result['reason'] = match[3]
    return result


def finger_metrics(lines):
    waits = [m.groups() for line in lines
             if (m := re.search(r'FINGER SETTLE: early=([01]) wait_ms=([\d.]+)', line))]
    return dict(commands=len(waits), early=sum(int(flag) for flag, _ in waits),
                wait_s=sum(float(ms) for _, ms in waits)/1000)


def seating_metrics(lines):
    starts, completed, adaptive = {}, {}, set()
    for line in lines:
        hit = re.search(r'\[([\d.]+)\] \[(queue_(?:left|right)_\d+)\]: '
                        r'(ADAPTIVE SEAT:|PRISM (?:SHELF )?SEAT step=(\d+))', line)
        if not hit:
            continue
        stamp, actor, _, step = hit.groups()
        if step is None:
            adaptive.add(actor)
            continue
        if step == '0':
            starts[actor] = float(stamp)
        if actor in starts and re.search(r'(?:contact|support)=1\b', line):
            completed.setdefault(actor, dict(steps=int(step), seconds=float(stamp)-starts[actor]))
    return dict(first_contact=completed, adaptive=sorted(adaptive))


def summarize(folder):
    """Keep overlapping stage timers separate from the motion time partition."""
    stats = json.loads((folder/'profile.json').read_text())
    shapes = {f'queue_right_{i}': route[0] for i, route in
              enumerate(pair_routes(stats.get('cylinder_last', False), stats.get('prism_first', False),
                                    stats.get('trio', False)))}
    with (folder/'events.csv').open(newline='') as stream:
        events = list(csv.DictReader(stream))
    starts = {}
    counts = {}
    totals = {}
    scene_times = []
    paired_durations = {}
    def add(name, seconds):
        counts[name] = counts.get(name,0) + 1
        totals[name] = totals.get(name,0.) + seconds

    for row in events:
        line, stamp = row['event'], float(row['monotonic_s'])
        if 'QUEUE SCENE VERIFIED:' in line and row.get('sim_s'):
            scene_times.append(float(row['sim_s']))
        actor = re.search(r'\[(queue_(?:right|left)_\d+)\]',line)
        if actor:
            key = actor[1]
            for name, begin, end in (
                    ('table_permit','LEFT SOURCE READY:', 'LEFT TABLE PERMIT ACCEPTED:'),
                    ('after_permit_plan','LEFT TABLE PERMIT ACCEPTED:', 'DEFERRED TABLE ROUTE QUALIFIED:'),
                    ('release_permit','LEFT RELEASE READY:', 'LEFT RELEASE PERMIT ACCEPTED:'),
                    ('right_start_to_route','PRISM OBJECT BINDING:', 'SHELF SEARCH QUALIFIED:'),
                    ('left_start_to_preflight','PRISM OBJECT BINDING:', 'PRISM PREFLIGHT PASSED:')):
                if key.startswith('queue_right_') != (name == 'right_start_to_route'):
                    continue
                if begin in line:
                    starts[key,name] = stamp
                if end in line and (key,name) in starts:
                    add(name,stamp-starts.pop((key,name)))
        timing = re.search(r'RIGHT SHELF LEG TIMING: planning_wall=([\d.]+) s execution_wall=([\d.]+) s trajectory_sim=([\d.]+)',line)
        if timing:
            for name, value in zip(('right_leg_plan','right_leg_execution','right_leg_sim'),timing.groups()):
                add(name,float(value))
            if actor and actor[1] in shapes:
                add(shapes[actor[1]] + '_leg_sim', float(timing[3]))
        paired = re.search(r'PAIRED START: segment=(\d+) duration=([\d.]+) sim s', line)
        if paired:
            paired_durations[paired[1]] = float(paired[2])
        if 'PAIRED PASSED:' in line:
            add('paired_segments',0)
    # Also support older runs where these markers were not copied to events.csv.
    log = folder / 'run.log'
    transitions = []
    alignments = {}
    alignment_attempts = []
    crossings = {}
    wrist_attempts = []
    turn_attempts = []
    entries = {}
    exits = {}
    retreats = {}
    lifts = {}
    route_profiles = {}
    route_pattern = re.compile(
        r'\[queue_(left|right)_(\d+)\]: ROUTE PROFILE: points=(\d+) compact=([01]) reduced=([01]) '
        r'fine=(\d+\.\d+) validate=(\d+\.\d+) buffers=(\d+\.\d+) timing_checks=(\d+\.\d+)')
    if log.is_file():
        with log.open(errors='replace') as lines:
            for line in lines:
                cross = re.search(r'\[queue_left_(\d+)\]: TABLE CROSS TIMING: adaptive=([01]) mode=(\w+) '
                                  r'dz_mm=(-?[\d.]+) angle_rad=([\d.]+) distance_m=([\d.]+) points=(\d+)', line)
                if cross:
                    crossings[cross[1]] = dict(enabled=cross[2]=='1', mode=cross[3], dz_mm=float(cross[4]),
                                               angle_rad=float(cross[5]), distance_m=float(cross[6]), points=int(cross[7]))
                carry_time = re.search(r'\[queue_left_(\d+)\]: LEFT TABLE CARRY PLAN TIMING: wall=([\d.]+) s', line)
                if carry_time and carry_time[1] in crossings:
                    crossings[carry_time[1]]['wall_s'] = float(carry_time[2])
                turn = turn_attempt(line)
                if turn:
                    turn_attempts.append(turn)
                wrist = re.search(r'\[queue_right_(\d+)\]: RIGHT WRIST REDUCED TIMING (PASSED|FALLBACK): (.*)', line)
                if wrist:
                    record = dict(task=int(wrist[1]), reduced=wrist[2]=='PASSED')
                    sizes = re.match(r'raw=(\d+) input=(\d+) wall=([\d.]+) s', wrist[3])
                    if sizes:
                        record.update(raw=int(sizes[1]), timing_points=int(sizes[2]), wall_s=float(sizes[3]))
                    elif not record['reduced']:
                        record['reason'] = wrist[3]
                    wrist_attempts.append(record)
                attempt = re.search(r'\[queue_left_(\d+)\]: LEFT ALIGN REDUCED TIMING (PASSED|FALLBACK): execution=([01])', line)
                if attempt:
                    alignment_attempts.append(dict(task=int(attempt[1]), reduced=attempt[2]=='PASSED',
                                                   execution=attempt[3]=='1'))
                route = route_pattern.search(line)
                if route:
                    row = route_profiles.setdefault(f'{route[1]}_{route[2]}',
                        dict(paths=0, points=0, reduced=0, compact=True))
                    row['paths'] += 1
                    row['points'] += int(route[3])
                    row['compact'] &= route[4] == '1'
                    row['reduced'] += int(route[5])
                    for key, value in zip(('fine_s', 'validate_s', 'buffers_s', 'timing_checks_s'), route.groups()[5:]):
                        row[key] = row.get(key, 0.) + float(value)
                lift = re.search(r'\[queue_(left|right)_(\d+)\]: PICK LIFT PLAN: scale=(\d+\.\d+) duration=(\d+\.\d+) sim s', line)
                if lift:
                    lifts[f'{lift[1]}_{lift[2]}'] = dict(scale=float(lift[3]), planned_sim_s=float(lift[4]))
                held = re.search(r'\[queue_(left|right)_(\d+)\]: PRISM (?:RIGHT )?PICK HOLD PASSED: .*?(?:rise|lift)=(\d+\.\d+) mm .*max_drift=(\d+\.\d+) mm max_angle=(\d+\.\d+) deg', line)
                if held:
                    key = f'{held[1]}_{held[2]}'
                    if key in lifts:
                        lifts[key].update(rise_mm=float(held[3]), max_drift_mm=float(held[4]), max_angle_deg=float(held[5]))
                retreat = re.search(r'\[queue_(left|right)_(\d+)\]: EMPTY RETREAT PLAN: scale=(\d+\.\d+) duration=(\d+\.\d+) sim s', line)
                if retreat:
                    retreats[f'{retreat[1]}_{retreat[2]}'] = dict(scale=float(retreat[3]), planned_sim_s=float(retreat[4]))
                plan = re.search(r'\[queue_left_(\d+)\]: SHELF EXIT PLAN: scale=(\d+\.\d+) duration=(\d+\.\d+) sim s', line)
                if plan:
                    exits[plan[1]] = dict(scale=float(plan[2]), planned_sim_s=float(plan[3]))
                hold = re.search(r'\[queue_left_(\d+)\]: PRISM RETREAT HOLD PASSED: .*max_drift=(\d+\.\d+) mm', line)
                if hold and hold[1] in exits:
                    exits[hold[1]]['max_drift_mm'] = float(hold[2])
                entry = re.search(r'\[queue_(left|right)_(\d+)\]: GRASP ENTRY PLAN: scale=(\d+\.\d+) duration=(\d+\.\d+) sim s', line)
                if entry:
                    entries[f'{entry[1]}_{entry[2]}'] = dict(scale=float(entry[3]), planned_sim_s=float(entry[4]))
                align = re.search(r'\[queue_left_(\d+)\]: TABLE ALIGN PLAN: scale=(\d+\.\d+) duration=(\d+\.\d+) sim s', line)
                if align:
                    alignments[align[1]] = dict(scale=float(align[2]), planned_sim_s=float(align[3]))
                pickup = re.search(r'PAIRED PICKUP: left task (\d+), right task (\d+)', line)
                if pickup:
                    transitions.append(dict(left=int(pickup[1]), right=int(pickup[2]), segments=[]))
                passed = re.search(r'PAIRED PASSED: segment=(\d+) overlap_samples=(\d+)', line)
                if passed and transitions and int(passed[2]) > 0:
                    transitions[-1]['segments'].append(int(passed[1]))
                actor = re.search(r'\[(queue_right_\d+)\]', line)
                if actor and actor[1] in shapes:
                    shape = shapes[actor[1]]
                    for marker in ('QUALIFIED', 'EXECUTED', 'FALLBACK'):
                        if f'DIRECT {shape.upper()} IK ' + marker in line:
                            key = f'direct_{shape}_' + marker.lower()
                            counts[key] = counts.get(key, 0) + 1
                if 'ENTRY TIMING TEST:' in line:
                    counts['forced_entry_tests'] = counts.get('forced_entry_tests', 0) + 1
                if 'ENTRY TIMING RECOVERED:' in line or 'PRISM TIMING FALLBACK:' in line:
                    arm = re.search(r'\[queue_(left|right)_\d+\]', line)
                    if arm:
                        key = arm[1] + ('_entry_recovered' if 'ENTRY TIMING RECOVERED:' in line
                                        else '_timing_fallback')
                        counts[key] = counts.get(key, 0) + 1
                recheck = re.search(r'RIGHT SHELF ROUTE RECHECK: wall=(\d+(?:\.\d+)?) s', line)
                if recheck:
                    add('right_route_recheck', float(recheck[1]))
                for label in ('PASSED', 'FALLBACK'):
                    if f'RIGHT SHELF REDUCED TIMING {label}:' in line:
                        key = 'right_reduced_' + label.lower()
                        counts[key] = counts.get(key, 0) + 1
    delta = stats['process_s']-stats['wall_s']
    stats['transitions'] = transitions
    stats['phase_rates'] = phase_rates(events, len(shapes))
    for phase in stats['phase_rates']:
        print(f"{phase['label']} — {phase['elapsed_s']:.1f} s, "
              f"{phase['sim_s']:.1f} sim s, RTF {phase['rtf']:.3f}")
    stats['transitions_verified'] = transitions_verified(transitions, len(shapes))
    for step in transitions:
        print(f"Sol görev {step['left']} + sağ görev {step['right']} — "
              f"{len(step['segments'])}/8 ortak hareket")
    if stats.get('trio') and not stats['transitions_verified']:
        print('İki görev geçişinin tüm ortak hareketleri doğrulanamadı.')
    measured = stats['measured_s']
    if stats.get('preview_transit') and log.exists():
        with log.open(errors='replace') as lines:
            drafts = stats['transit_previews'] = transit_metrics(lines)
        checks = sum(len(t['checked']) for t in drafts.values())
        replans = sum(len(t['replan']) for t in drafts.values())
        wait = sum(t.get('wait_s', 0) for t in drafts.values())
        print(f"Sağ taşıma ön planı — doğrulanan bölüm {checks}, yeniden hesaplanan {replans}, "
              f"ek bekleme {wait:.3f} s")
        if not drafts:
            print("Taşıma ön planı kaydı bulunamadı.")
        for index, task in sorted(drafts.items()):
            print(f"Sağ görev {index+1} — hesap {task.get('plan_s', 0):.3f} s, "
                  f"doğrulanan {task['checked']}, tekrar {task['replan']}", task.get('fallback',''))
        if 'right_route_recheck' in totals:
            print(f"Bekleme dahil raf yolu yeniden kontrolü {totals['right_route_recheck']+wait:.2f} s")
    if stats.get('preview_entry') and log.exists():
        with log.open(errors='replace') as lines:
            previews = stats['entry_previews'] = preview_metrics(lines)
        print(f"Sol kavrama ön planı — kullanılan {sum('check_s' in t for t in previews.values())}, "
              f"yeniden planlanan {sum('fallback' in t for t in previews.values())}")
        for index, task in sorted(previews.items()):
            overlap = f"{task['overlap_s']:.3f} s" if 'overlap_s' in task else 'ölçülemedi'
            print(f"Görev {index+1} — hesap {task.get('plan_s', 0):.3f} s, "
                  f"ortak hareket komutuyla çakışma {overlap}, "
                  f"kontrol {task.get('check_s', 0):.3f} s", task.get('fallback', ''))
    if 'idle_s' in stats:
        print(f"İki kolun da hareketsiz ölçüldüğü süre — {stats['idle_s']:.1f} s")
    if stats.get('adaptive_fingers') and log.exists():
        with log.open(errors='replace') as lines:
            fingers = stats['finger_settle'] = finger_metrics(lines)
        print(f"Parmak beklemesi — erken biten {fingers['early']}/{fingers['commands']}, "
              f"iki tutucu toplamı {fingers['wait_s']:.1f} s (çakışmalar dahil)")
    if stats.get('omit_idle_contacts'):
        print(f"Gazebo temas sensörü kapalı — {len(stats.get('idle_contacts_omitted', []))} görev dışı nesne")
    consistent = abs(delta)<=max(2,stats['process_s']*.01)
    stats['wrist_attempts'] = wrist_attempts
    stats['turn_attempts'] = turn_attempts
    if turn_attempts or stats.get('reduce_turn_timing'):
        passed_turns = [a for a in turn_attempts if a['reduced']]
        print(f"Sağ kol ilk dönüş — azaltılmış hesap {len(passed_turns)}, "
              f"tam hesaba dönüş {len(turn_attempts)-len(passed_turns)}, "
              f"başarılı hesaplar {sum(a.get('wall_s', 0) for a in passed_turns):.2f} s")
    if wrist_attempts or stats.get('reduce_wrist_timing'):
        passed = sum(a['reduced'] for a in wrist_attempts)
        print(f"Sağ bilek ön kontrolü — azaltılmış giriş {passed}/{len(wrist_attempts)}, "
              f"tam hesaba dönüş {len(wrist_attempts)-passed}")
    stats['table_crossings'] = crossings
    modes = {'standard':'azaltılmış', 'adaptive':'uyarlamalı', 'fallback':'tam hesaba dönüş',
             'full':'tam hesap', 'forced':'tanılama'}
    for index, row in crossings.items():
        if 'wall_s' in row:
            print(f"Masaya taşıma planı {int(index)+1} — {modes.get(row['mode'], row['mode'])}, "
                  f"Δz {row['dz_mm']:.6f} mm, açı {row['angle_rad']:.8f} rad, "
                  f"{row['points']} nokta, {row['wall_s']:.3f} s")
    stats['alignment_attempts'] = alignment_attempts
    if alignment_attempts:
        executions = [a for a in alignment_attempts if a['execution']]
        print(f"Masa hizalama zamanlaması — uygulamada azaltılmış giriş "
              f"{sum(a['reduced'] for a in executions)}/{len(shapes)}, "
              f"ön kontrol dahil tam hesaba dönüş {sum(not a['reduced'] for a in alignment_attempts)}")
    stats['route_profiles'] = route_profiles
    for arm, label in (('left', 'Sol'), ('right', 'Sağ')):
        rows = [row for key, row in route_profiles.items() if key.startswith(arm+'_')]
        if rows:
            def total(key):
                return sum(row[key] for row in rows)
            print(f"{label} kol ({total('paths')} yol, {total('points')} nokta) — "
                  f"yol hesabı {total('fine_s'):.2f} s, doğrulama {total('validate_s'):.2f} s, "
                  f"kopyalama ve hazırlık {total('buffers_s'):.2f} s, "
                  f"zamanlama ve son kontroller {total('timing_checks_s'):.2f} s")
    stats['pick_lifts'] = lifts
    stats.update(table_alignments=alignments, grasp_entries=entries, shelf_exits=exits, empty_retreats=retreats)
    stats.update(clock_delta_s=delta,clocks_consistent=consistent,paired_durations_sim_s=paired_durations,
                 event_counts=counts,stage_totals_s=totals)
    if len(scene_times) == 2 and scene_times[1] > scene_times[0]:
        stats['scene_sim_s'] = scene_times[1] - scene_times[0]
        print(f"İki sahne doğrulaması arası {stats['scene_sim_s']:.1f} simülasyon saniyesi")
    if log.exists():
        with log.open(errors='replace') as lines:
            stats['seating'] = seating_metrics(lines)
        seats = stats['seating']['first_contact']
        if seats:
            print(f"İlk temasa kadar — {len(seats)} yerleştirme, "
                  f"{sum(x['steps'] for x in seats.values())} adım, "
                  f"{sum(x['seconds'] for x in seats.values()):.1f} s | "
                  f"Uyarlamalı ilk adım {len(stats['seating']['adaptive'])}")
            if stats.get('two_step_seating'):
                count = sum(x['steps'] == 2 for x in seats.values())
                print(f"İki adımda ilk temas — {count}/{len(seats)}")
    (folder/'summary.json').write_text(json.dumps(stats,indent=2))
    print(f"Sonuç {stats['result']} | Sayaç {stats['process_s']:.1f} s | Sistem saati {stats['wall_s']:.1f} s")
    if not consistent:
        print('Saatler tutarsız. Toplam süreleri hız karşılaştırmasında kullanma.')
    if measured:
        print(f"Örneklenen {measured:.1f} s | RTF {stats['rtf']:.3f} | "
              f"İki kol birlikte {stats['both_s']:.1f} s | Eksik aralık {stats['missing_s']:.1f} s")
    else:
        print('Eklem hareketi ölçülemedi.')
    print(f"Ortak hareket {counts.get('paired_segments',0)} | Sağ kol raf hareketleri "
          f"{totals.get('right_leg_sim',0):.1f} sim s")
    if 'table_permit' in totals and 'release_permit' in totals:
        print(f"Masa izni bekleme — yaklaşma {totals['table_permit']:.1f} s, "
              f"bırakma {totals['release_permit']:.1f} s, "
              f"toplam {totals['table_permit']+totals['release_permit']:.1f} s")
    if 'after_permit_plan' in totals:
        print(f"İzin sonrası rota kontrolü — {totals['after_permit_plan']:.1f} s")
    if 'right_route_recheck' in totals:
        print(f"Raf yolu yeniden kontrolü {totals['right_route_recheck']:.1f} s "
              f"({counts['right_route_recheck']} rota) | Azaltılmış zamanlama "
              f"{counts.get('right_reduced_passed', 0)} | Tam hesaba dönüş "
              f"{counts.get('right_reduced_fallback', 0)}")
    if alignments:
        print(f"Masa hizalama planları — {len(alignments)} görev, "
              f"{sum(a['planned_sim_s'] for a in alignments.values()):.2f} sim s")
    for i, shape in enumerate(shapes.values()):
        plan = exits.get(str(i))
        if plan:
            segment = str(8*(i-1)+3)
            detail = f"Raftan çıkış {i+1} ({shape}) — sol plan {plan['planned_sim_s']:.2f} sim s"
            if i and segment in paired_durations:
                detail += f", ortak #{segment} {paired_durations[segment]:.2f} sim s"
            if 'max_drift_mm' in plan:
                detail += f", en yüksek sapma {plan['max_drift_mm']:.3f} mm"
            print(detail)
    for i in range(len(shapes)):
        left, right = retreats.get(f'left_{i}'), retreats.get(f'right_{i}')
        if left and right:
            detail = (f"Boş geri çekilme {i+1} — masa {left['planned_sim_s']:.2f} sim s, "
                      f"raf {right['planned_sim_s']:.2f} sim s")
            segment = str(8*i+7)
            if segment in paired_durations and str(i+1) in alignments:
                detail += (f", sonraki hizalama {alignments[str(i+1)]['planned_sim_s']:.2f} sim s, "
                           f"ortak #{segment} {paired_durations[segment]:.2f} sim s")
            print(detail)
    for i in range(len(shapes)):
        for arm, label in (('left', 'sol'), ('right', 'sağ')):
            plan = lifts.get(f'{arm}_{i}')
            if plan and 'max_drift_mm' in plan:
                print(f"Kaldırma {i+1} ({label}) — plan {plan['planned_sim_s']:.2f} sim s, "
                      f"yükselme {plan['rise_mm']:.3f} mm, en yüksek sapma {plan['max_drift_mm']:.3f} mm")
        segment = str(8*i+2)
        if segment in paired_durations and f'left_{i+1}' in lifts and f'right_{i}' in lifts:
            print(f"Ortak kaldırma #{segment} — {paired_durations[segment]:.3f} sim s")
    if paired_durations:
        for i in range(1, len(shapes)):
            left, right = entries.get(f'left_{i}'), entries.get(f'right_{i-1}')
            segment = str(8*(i-1)+1)
            if left and right and segment in paired_durations:
                print(f"Kavrama yaklaşması #{segment} — sol {left['planned_sim_s']:.2f}, "
                      f"sağ {right['planned_sim_s']:.2f}, ortak {paired_durations[segment]:.2f} sim s")
        if counts.get('forced_entry_tests'):
            print('Tanılama koşusu — giriş zamanlaması hatası kasıtlı tetiklendi.')
        print(f"Giriş zamanlaması yeniden hesaplandı — sol {counts.get('left_entry_recovered', 0)}, "
              f"sağ {counts.get('right_entry_recovered', 0)}")
        longest = max(paired_durations, key=paired_durations.get)
        print(f"En uzun ortak hareket #{longest} ({paired_durations[longest]:.1f} sim s) | "
              f"Yedek zamanlama — sol {counts.get('left_timing_fallback', 0)}, "
              f"sağ {counts.get('right_timing_fallback', 0)}")
    for index, shape in enumerate(shapes.values()):
        if not stats.get('direct_' + shape):
            continue
        label = {'cube': 'Küp', 'prism': 'Prizma', 'cylinder': 'Silindir'}[shape]
        leg = shape + '_leg_sim'
        if counts.get(f'direct_{shape}_executed'):
            route = 'doğrudan yaklaşım uygulandı'
        elif counts.get(f'direct_{shape}_fallback'):
            route = 'standart rotaya dönüldü'
        elif index < len(shapes)-1 and counts.get(leg) and not stats.get('paired_direct'):
            route = 'eşzamanlı standart rota'
        else:
            route = 'doğrudan yaklaşım doğrulanmadı'
        print(f"{label} için {route} | {counts.get(leg, 0)} hareket, "
              f"{totals.get(leg, 0):.2f} sim s")
    return stats


class Samples:
    """Integrate only fresh consecutive measurements during scene verification."""
    def __init__(self):
        self.clock = None
        self.previous = None
        self.active = False
        self.bins = [0.] * 4
        self.sim_s = self.observed_s = self.gaps_s = 0.

    def joints(self, now, q):
        if not self.active or self.clock is None:
            return
        if self.previous is not None:
            stamp, old_sim, old = self.previous
            dt = now - stamp
            if dt < .05:
                return
            delta = self.clock - old_sim
            if dt > .5 or delta < 0:
                self.gaps_s += dt
            else:
                self.sim_s += delta
                self.observed_s += dt
                mask = sum(1 << arm for arm in range(2)
                           if any(abs(a-b) > 1e-5 for a,b in zip(q[arm],old[arm])))
                self.bins[mask] += dt
        self.previous = now, self.clock, q

    def summary(self):
        return dict(zip(('idle_s','left_only_s','right_only_s','both_s'),self.bins),
                    measured_s=self.observed_s, missing_s=self.gaps_s, sim_s=self.sim_s,
                    rtf=self.sim_s/self.observed_s if self.observed_s else None)


def graphics_environment(requested):
    """Return child environment and probe result without changing the shell."""
    if not requested:
        return None, None
    default = os.environ.copy()
    default.pop('GALLIUM_DRIVER', None)
    default.pop('MESA_D3D12_DEFAULT_ADAPTER_NAME', None)
    candidate = dict(default, GALLIUM_DRIVER='d3d12', MESA_D3D12_DEFAULT_ADAPTER_NAME='NVIDIA')
    try:
        probe = subprocess.run(['glxinfo', '-B'], env=dict(candidate, LC_ALL='C'),
                               capture_output=True, text=True, errors='replace', timeout=8)
        renderer = re.search(r'^OpenGL renderer string:[ \t]*(.+)$', probe.stdout, re.I | re.M)
        if (probe.returncode == 0 and renderer
                and re.search(r'D3D12.*\bNVIDIA\b', renderer[1], re.I)
                and re.search(r'^\s*Accelerated:\s*yes\s*$', probe.stdout, re.I | re.M)):
            print(f'Grafik ön kontrolü — {renderer[1]}', flush=True)
            return candidate, renderer[1]
        reason = renderer[1] if renderer else 'NVIDIA hızlandırması doğrulanamadı'
    except (OSError, subprocess.TimeoutExpired) as exc:
        reason = str(exc)
    print(f'Uyarı — {reason}. Varsayılan grafik ayarları kullanılacak.', flush=True)
    return default, None


def alignment_options(parser):
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--faster-table-align', dest='align_scale', action='store_const',
                       const=.045, default=.030, help='Masa hizalama katsayısı 0,045')
    group.add_argument('--table-align-060', dest='align_scale', action='store_const',
                       const=.060, help='Gazebo deneyinde masa hizalama katsayısı 0,060')
    group.add_argument('--table-align-080', dest='align_scale', action='store_const',
                       const=.080, help='Gazebo deneyinde masa hizalama katsayısı 0,080')


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', type=Path, help='Henüz oluşturulmamış ölçüm klasörü')
    parser.add_argument('--gui',action='store_true')
    alignment_options(parser)
    parser.add_argument('--preview-transit', action='store_true',
                        help='Sağ kol kaldırırken doğrudan raf rotasının taşıma bölümlerini hazırla')
    parser.add_argument('--preview-entry', action='store_true',
                        help='Eşli yaklaşmada sol kavrama yolunu önceden hesapla ve varışta doğrula')
    parser.add_argument('--reduce-turn-timing', action='store_true',
                        help='Sağ kol ilk dönüşünde zamanlama girdisini azalt (--reduce-shelf-timing-points gerekir)')
    parser.add_argument('--adaptive-fingers', action='store_true',
                        help='İki parmak hedefte kararlıysa komut sonrası beklemeyi erken bitir')
    parser.add_argument('--two-step-seating', action='store_true',
                        help='Uyarlamalı inişi aç ve uygun boşlukta iki adımda teması hedefle')
    parser.add_argument('--adaptive-seating', action='store_true',
                        help='İlk temassız iniş adımını ölçülen boşluğa göre ayarla')
    parser.add_argument('--faster-pick-lift', action='store_true',
                        help='İki kolun kavrama sonrası 40 mm kaldırma ölçeğini 0.030 yap')
    parser.add_argument('--faster-empty-retreat', action='store_true',
                        help='Bırakma sonrası 120 mm geri çekilmeyi hızlandır (masa 0.060, raf 0.045)')
    parser.add_argument('--faster-shelf-exit', action='store_true',
                        help='Sol kolun 120 mm yatay raf çıkışında 0.040 ölçeğini dene')
    parser.add_argument('--faster-grasp-entry', action='store_true',
                        help='Boş tutucuyla son yaklaşmada iki kol için 0.045 ölçeğini dene')
    parser.add_argument('--omit-idle-contacts', action='store_true',
                        help='Görev dışı nesnelerin Gazebo temas sensörünü kaldır (--lighter-idle gerekir)')
    parser.add_argument('--lighter-idle',action='store_true',
                        help='Kuyruk dışı nesnelerin konumlarını 25 Hz ile yayınla, temaslarını ROS’a taşıma')
    parser.add_argument('--reuse-pregrasp', action='store_true',
                        help='Başarılı görevlerdeki sol kol duruşlarını kaydet ve yeniden dene')
    parser.add_argument('--light-gui', action='store_true', help='Gazebo Harmonic için sade görünüm (--gui ile)')
    parser.add_argument('--nvidia', action='store_true', help='WSLg üzerinde NVIDIA hızlandırmasını dene (--gui ile)')
    parser.add_argument('--faster-shelf-transit',action='store_true')
    parser.add_argument('--reduce-shelf-timing-points',action='store_true')
    parser.add_argument('--faster-free-motion',action='store_true')
    parser.add_argument('--speed-stage1',action='store_true')
    carry = parser.add_mutually_exclusive_group()
    carry.add_argument('--faster-carry',action='store_true')
    carry.add_argument('--carry-stage3',action='store_true')
    carry.add_argument('--carry-stage2',action='store_true')
    carry.add_argument('--carry-scale-10',action='store_true')
    parser.add_argument('--direct-cube',action='store_true')
    parser.add_argument('--direct-cylinder',action='store_true')
    parser.add_argument('--direct-prism',action='store_true')
    parser.add_argument('--paired-direct',action='store_true')
    order = parser.add_mutually_exclusive_group()
    order.add_argument('--cylinder-last',action='store_true',help='önce küp, sonra silindir taşı')
    order.add_argument('--prism-first',action='store_true',help='önce prizma, sonra silindir taşı')
    order.add_argument('--trio',action='store_true',help='prizma, silindir ve küpü aynı oturumda taşı')
    parser.add_argument('--verify',choices=('full','fast'),default='full')
    parser.add_argument('--reduce-wrist-timing', action='store_true',
                        help='Sağ kolun standart rota ön kontrolünde 90 derecelik bilek dönüşü zamanlamasını sadeleştir')
    parser.add_argument('--adaptive-cross-timing', action='store_true',
                        help='Masaya uzun taşımalarda 1 mm dahil yükseklik farkına kadar azaltılmış zamanlamayı dene')
    parser.add_argument('--reduce-align-timing', action='store_true',
                        help='Sol kolun masa hizalamasında zamanlama girdisini azalt')
    parser.add_argument('--compact-routes',action='store_true',
                        help='Rota noktalarının gereksiz kopyalarını azalt')
    parser.add_argument('--prewarm-release-gate',action='store_true',
                        help='Bırakma izni sürecini sağ kol çalışırken hazırla (--adaptive-gate gerekir)')
    parser.add_argument('--adaptive-gate',action='store_true',
                        help='Gazebo masa izni için güncel geri bildirim bekle (--verify fast)')
    parser.add_argument('--summarize',type=Path,help='önceki bir ölçümü tekrar özetle')
    args = parser.parse_args()
    if args.summarize:
        summarize(args.summarize)
        return
    routes = pair_routes(args.cylinder_last, args.prism_first, args.trio)
    if args.direct_prism and not (args.prism_first or args.trio):
        parser.error('--direct-prism için --prism-first veya --trio gerekiyor.')
    if args.paired_direct and not any(getattr(args, 'direct_' + r[0]) for r in routes[:-1]):
        parser.error('Eşzamanlı taşınacak nesnelerden birinin doğrudan rota seçeneğini açın.')
    if args.prewarm_release_gate and not args.adaptive_gate:
        parser.error('--prewarm-release-gate için --adaptive-gate gerekiyor.')
    if args.adaptive_gate and args.verify != 'fast':
        parser.error('--adaptive-gate için --verify fast gerekiyor.')
    if args.reduce_turn_timing and not args.reduce_shelf_timing_points:
        parser.error('--reduce-turn-timing için --reduce-shelf-timing-points gerekiyor.')
    if args.two_step_seating:
        args.adaptive_seating = True
    if args.omit_idle_contacts and not args.lighter_idle:
        parser.error('--omit-idle-contacts için --lighter-idle gerekiyor.')
    if args.nvidia and not args.gui:
        parser.error('--nvidia için --gui gerekiyor.')
    child_env, nvidia_renderer = graphics_environment(args.nvidia)
    if args.light_gui and not args.gui:
        parser.error('--light-gui için --gui gerekiyor.')
    child_env = dict(child_env if child_env is not None else os.environ,
                     FR3_PROFILE_LIGHT_GUI='1' if args.light_gui else '0',
                     FR3_PROFILE_WRIST_TIMING='1' if args.reduce_wrist_timing else '0',
                     FR3_PROFILE_ACROSS_TIMING='1' if args.adaptive_cross_timing else '0',
                     FR3_PROFILE_ALIGN_TIMING='1' if args.reduce_align_timing else '0',
                     FR3_PROFILE_COMPACT_ROUTES='1' if args.compact_routes else '0',
                     FR3_PROFILE_PREWARM_GATE='1' if args.prewarm_release_gate else '0',
                     FR3_PROFILE_ADAPTIVE_GATE='1' if args.adaptive_gate else '0',
                     FR3_PROFILE_OMIT_IDLE_CONTACTS='1' if args.omit_idle_contacts else '0',
                     FR3_PROFILE_IDLE='1' if args.lighter_idle else '0',
                     FR3_PROFILE_PREVIEW_TRANSIT='1' if args.preview_transit else '0',
                     FR3_PROFILE_PREVIEW_ENTRY='1' if args.preview_entry else '0',
                     FR3_PROFILE_TURN_TIMING='1' if args.reduce_turn_timing else '0',
                     FR3_PROFILE_FINGERS='1' if args.adaptive_fingers else '0',
                     FR3_PROFILE_TWO_STEP='1' if args.two_step_seating else '0',
                     FR3_PROFILE_SEATING='1' if args.adaptive_seating else '0',
                     FR3_PROFILE_PICK_LIFT='1' if args.faster_pick_lift else '0',
                     FR3_PROFILE_EMPTY_RETREAT='1' if args.faster_empty_retreat else '0',
                     FR3_PROFILE_SHELF_EXIT='1' if args.faster_shelf_exit else '0',
                     FR3_PROFILE_ENTRY='1' if args.faster_grasp_entry else '0',
                     FR3_PROFILE_ALIGN={.030:'0', .045:'1', .060:'2', .080:'3'}[args.align_scale])
    Path('log').mkdir(exist_ok=True)
    if args.output_dir is None:
        folder = Path(tempfile.mkdtemp(dir='log',prefix='pair_profile_')).resolve()
    else:
        folder = args.output_dir.resolve()
        folder.mkdir(exist_ok=False)
    print(folder,flush=True)
    inv = Inventory(Inventory.initial_state('mixed'))
    keys = []
    for _, source, target in routes:
        task = inv.prepare(source, target)
        keys.append(transfer_profile(inv.data['objects'][task['object_id']]) + '_' + source)
    seed_file = folder.parent / 'pregrasp_seeds.json'
    candidates = {}
    seeds = load_seeds(seed_file) if args.reuse_pregrasp else {}
    for key in keys:
        child_env.pop('FR3_PROFILE_SEED_' + key, None)
    offered = [key for key in keys[1:] if key in seeds]
    for key in offered:
        child_env['FR3_PROFILE_SEED_' + key] = ' '.join(map(str, seeds[key]))
    if args.reuse_pregrasp:
        print(f'Kayıtlı kavrama adayı {len(offered)}/{len(keys)-1} — {seed_file}', flush=True)
    state = folder/'state.json'
    state.write_text(json.dumps(inv.data))
    command = ['ros2','run','fr3_task_interface','task_menu','--state',str(state),
               '--run-all','--overlap','--pipeline','--early-table',
               '--reuse-shelf-route','--reduce-table-timing-points']
    command.extend(['--verify', args.verify])
    if not args.gui:
        command.append('--headless')
    if args.faster_shelf_transit:
        command.append('--faster-shelf-transit')
    if args.reduce_shelf_timing_points:
        command.append('--reduce-shelf-timing-points')
    if args.faster_free_motion:
        command.append('--faster-free-motion')
    if args.speed_stage1:
        command.append('--speed-stage1')
    if args.faster_carry:
        command.append('--faster-carry')
    if args.carry_stage3:
        command.append('--carry-stage3')
    if args.carry_stage2:
        command.append('--carry-stage2')
    if args.carry_scale_10:
        command.append('--carry-scale-10')
    if args.direct_cube:
        command.append('--direct-cube')
    if args.direct_cylinder:
        command.append('--direct-cylinder')
    if args.direct_prism:
        command.append('--direct-prism')
    if args.paired_direct:
        command.append('--paired-direct')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('pair_profile')
    samples = Samples()
    names = [[f'{arm}_fr3v2_joint{i}' for i in range(1,8)] for arm in ('left','right')]

    def clock(msg):
        samples.clock = msg.clock.sec + msg.clock.nanosec*1e-9

    def joints(msg):
        if samples.active:
            values = dict(zip(msg.name,msg.position))
            if all(k in values for arm in names for k in arm):
                samples.joints(time.monotonic(), [[values[k] for k in arm] for arm in names])

    node.create_subscription(Clock,'/clock',clock,qos_profile_sensor_data)
    node.create_subscription(JointState,'/joint_states',joints,qos_profile_sensor_data)
    stop = threading.Event()

    def listen():
        while not stop.is_set():
            rclpy.spin_once(node,timeout_sec=.1)

    thread = threading.Thread(target=listen)
    thread.start()
    markers = re.compile(r'QUEUE SCENE VERIFIED|OBJECT BINDING|PREFLIGHT PASSED|SHELF SEARCH QUALIFIED|'
                         r'PAIRED (START|PASSED)|HOLD PASSED|PLACE PASSED|PERMIT ACCEPTED|DEFERRED TABLE ROUTE QUALIFIED|'
                         r'RELEASE READY|SOURCE READY|LEG TIMING|CARRY PLAN TIMING|PARK PASSED|FAILED|'
                         r'\[arm_[12]_controller\]: (Accepted new action goal|Goal reached)')
    start, epoch = time.monotonic(), time.time()
    verified = 0
    light_config = False
    gate_windows = 0
    prewarmed = set()
    try:
        with (folder/'run.log').open('w',buffering=1) as log, (folder/'events.csv').open('w',newline='') as events, \
                subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,
                                 env=child_env) as process:
            writer = csv.writer(events)
            writer.writerow(['monotonic_s','wall_s','sim_s','event'])
            for line in process.stdout:
                log.write(line)
                if any(marker in line for marker in ('IDLE POSE 25 Hz:', 'TABLE ALIGN PLAN:',
                                                      'GRASP ENTRY PLAN:', 'SHELF EXIT PLAN:', 'EMPTY RETREAT PLAN:',
                                                      'PICK LIFT PLAN:', 'LEFT ALIGN REDUCED TIMING',
                                                      'RIGHT WRIST REDUCED TIMING', 'ENTRY PREVIEW', 'TRANSIT PREVIEW')):
                    print(line.strip(),flush=True)
                warm = re.search(r'\[queue_table_gate_(\d+)_permit\]: PREWARMED RELEASE GATE:', line)
                if warm:
                    prewarmed.add(int(warm[1]))
                    print(line.strip(),flush=True)
                if 'ADAPTIVE GATE WINDOW:' in line:
                    gate_windows += 1
                    print(line.strip(),flush=True)
                if args.reuse_pregrasp and 'PREGRASP SEED' in line:
                    record_seed(line, keys, candidates)
                    print(line.strip(), flush=True)
                if 'LIGHT GUI CONFIG:' in line:
                    light_config = True
                    print(line.strip(), flush=True)
                if 'QUEUE SCENE VERIFIED:' in line:
                    verified += 1
                    samples.active = verified == 1
                if markers.search(line):
                    writer.writerow([time.monotonic()-start,time.time()-epoch,samples.clock,line.strip()])
                    events.flush()
                if any(marker in line for marker in ('PLACE PASSED', 'FAILED', 'DIRECT CYLINDER IK',
                                                     'DIRECT CUBE IK', 'DIRECT PRISM IK', 'ENTRY TIMING ', 'PRISM TIMING FALLBACK:')):
                    print(line.strip(),flush=True)
            code = process.wait()
    finally:
        stop.set()
        thread.join()
        node.destroy_node()
        rclpy.shutdown()
    stats = samples.summary()
    stats.update(reuse_pregrasp=args.reuse_pregrasp, pregrasp_offered=offered)
    stats.update(reduce_wrist_timing=args.reduce_wrist_timing)
    stats.update(adaptive_cross_timing=args.adaptive_cross_timing)
    stats.update(reduce_align_timing=args.reduce_align_timing)
    stats.update(compact_routes=args.compact_routes)
    stats.update(prewarm_release_gate=args.prewarm_release_gate, prewarmed_tasks=sorted(prewarmed))
    stats.update(adaptive_gate=args.adaptive_gate, gate_windows=gate_windows)
    stats.update(preview_transit=args.preview_transit)
    stats.update(preview_entry=args.preview_entry)
    stats.update(reduce_turn_timing=args.reduce_turn_timing)
    stats.update(adaptive_fingers=args.adaptive_fingers)
    stats.update(adaptive_seating=args.adaptive_seating, two_step_seating=args.two_step_seating)
    stats.update(faster_pick_lift=args.faster_pick_lift)
    stats.update(faster_empty_retreat=args.faster_empty_retreat)
    stats.update(faster_shelf_exit=args.faster_shelf_exit)
    stats.update(faster_grasp_entry=args.faster_grasp_entry)
    stats.update(faster_table_align=args.align_scale == .045, table_align_scale=args.align_scale)
    stats.update(process_s=time.monotonic()-start,wall_s=time.time()-epoch,gui=args.gui,
                 scene_checks=verified,exit_code=code,nvidia_requested=args.nvidia,
                 nvidia_probe_renderer=nvidia_renderer, light_gui_requested=args.light_gui,
                 light_gui_configured=light_config)
    reports = list(folder.glob('simulation_runs/*/report.json'))
    report = json.loads(reports[0].read_text()) if len(reports)==1 else {}
    stats.update(omit_idle_contacts=args.omit_idle_contacts,
                 idle_contacts_omitted=report.get('idle_contacts_omitted', []))
    stats.update(lighter_idle=args.lighter_idle,idle_pose_25hz=report.get('idle_pose_25hz',[]))
    expected_idle = set(inv.data['objects']) - {t['object_id'] for t in inv.data['tasks']} if args.lighter_idle else set()
    stats.update(result=report.get('status'),queue_s=report.get('elapsed_s'),
                 faster_shelf_transit=report.get('faster_shelf_transit',False),
                 reduce_shelf_timing_points=report.get('reduce_shelf_timing_points',False),
                 faster_free_motion=report.get('faster_free_motion',False),
                 speed_stage1=report.get('speed_stage1',False),
                 faster_carry=report.get('faster_carry',False),
                 carry_stage3=report.get('carry_stage3',False),
                 carry_stage2=report.get('carry_stage2',False),
                 carry_scale_10=report.get('carry_scale_10',False),
                 direct_cube=report.get('direct_cube',False),
                 direct_cylinder=report.get('direct_cylinder',False),
                 direct_prism=report.get('direct_prism',False),
                 prism_first=args.prism_first,
                 trio=args.trio,
                 paired_direct=report.get('paired_direct',False),
                 cylinder_last=args.cylinder_last,
                 verify=report.get('verify','full'))
    (folder/'profile.json').write_text(json.dumps(stats,indent=2))
    summary = summarize(folder)
    failed = (code or light_config != args.light_gui or verified != 2 or stats['result']!='succeeded' or not stats['measured_s']
            or report.get('completed') != len(routes) or stats['faster_shelf_transit'] != args.faster_shelf_transit
            or stats['reduce_shelf_timing_points'] != args.reduce_shelf_timing_points
            or stats['faster_free_motion'] != args.faster_free_motion
            or stats['speed_stage1'] != args.speed_stage1
            or stats['faster_carry'] != args.faster_carry
            or stats['carry_stage3'] != args.carry_stage3
            or stats['carry_stage2'] != args.carry_stage2
            or stats['carry_scale_10'] != args.carry_scale_10
            or stats['direct_cube'] != args.direct_cube
            or stats['direct_cylinder'] != args.direct_cylinder
            or stats['direct_prism'] != args.direct_prism
            or stats['paired_direct'] != args.paired_direct
            or stats['verify'] != args.verify
            or (args.faster_pick_lift and not fast_lifts_verified(summary['pick_lifts'], len(routes)))
            or (args.faster_empty_retreat and not fast_retreats_verified(summary['empty_retreats'], len(routes)))
            or (args.faster_shelf_exit and any(
                summary['shelf_exits'].get(str(i), {}).get('scale') != .040
                or 'max_drift_mm' not in summary['shelf_exits'][str(i)] for i in range(len(routes))))
            or (args.faster_grasp_entry and any(
                summary['grasp_entries'].get(f'{arm}_{i}', {}).get('scale') != .045
                for arm in ('left', 'right') for i in range(len(routes))))
            or (args.align_scale != .030 and any(
                summary['table_alignments'].get(str(i), {}).get('scale') != args.align_scale for i in range(len(routes))))
            or sorted(stats['idle_contacts_omitted']) != (sorted(expected_idle) if args.omit_idle_contacts else [])
            or set(stats['idle_pose_25hz']) != expected_idle
            or (args.adaptive_cross_timing and any(
                not summary['table_crossings'].get(str(i), {}).get('enabled')
                or 'wall_s' not in summary['table_crossings'][str(i)] for i in range(len(routes))))
            or (args.reduce_align_timing and
                {a['task'] for a in summary['alignment_attempts'] if a['execution']} != set(range(len(routes))))
            or (args.compact_routes and not compact_routes_verified(summary['route_profiles'], len(routes)))
            or (args.prewarm_release_gate and prewarmed != set(range(1, len(routes))))
            or (args.adaptive_gate and gate_windows != 2 * (len(routes)-1))
            or summary['event_counts'].get('paired_segments') != 8 * (len(routes)-1)
            or (args.trio and not summary['transitions_verified']))
    if args.reuse_pregrasp:
        save_seeds(seed_file, keys, candidates, not failed)
    if failed:
        raise SystemExit('Aktarım veya ölçüm tamamlanamadı. run.log dosyasına bak.')
    if args.reuse_pregrasp:
        print(f'Bu oturumda kaydedilen kavrama duruşu sayısı — {len(candidates)}')


if __name__ == '__main__':
    main()
